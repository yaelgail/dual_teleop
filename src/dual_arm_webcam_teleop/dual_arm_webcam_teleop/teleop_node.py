import time
import math
import json
import os
import threading
import cv2
import mediapipe as mp
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from xarm_msgs.srv import GripperMove
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration as RosDuration


class TeleopNode(Node):
    """
    Controls two xArm6 robots in real time using hand tracking from a webcam.

    Left hand -> left arm, right hand -> right arm. Wrist position in camera
    space maps to lateral (Y) and vertical (Z) end-effector velocity via
    MoveIt Servo. The gripper can be triggered with keyboard keys.
    """

    def __init__(self):
        super().__init__("teleop_node")
        self.mp_hands = mp.solutions.hands
        self.mp_draw = mp.solutions.drawing_utils
        self._load_params()
        self._setup_ros()
        self._init_state()

    # -------------------------------------------------------------------------
    # Initialization
    # -------------------------------------------------------------------------

    def _load_params(self):
        """Declare and read all ROS parameters in one place."""
        # Camera
        self.declare_parameter("camera_index", 0)
        self.declare_parameter("camera_fps", 30.0)
        self.declare_parameter("min_detection_confidence", 0.6)
        self.declare_parameter("min_tracking_confidence", 0.6)
        self.declare_parameter("max_num_hands", 2)
        self.camera_index = int(self.get_parameter("camera_index").value)
        self.camera_fps = float(self.get_parameter("camera_fps").value)
        self.min_det = float(self.get_parameter("min_detection_confidence").value)
        self.min_track = float(self.get_parameter("min_tracking_confidence").value)
        self.max_hands = int(self.get_parameter("max_num_hands").value)

        # Arm control — lower max speeds keep the arm away from workspace edges
        # and reduce singularity stops during normal operation
        self.declare_parameter("dead_zone", 0.05)
        self.declare_parameter("ema_alpha", 0.25)
        self.declare_parameter("max_linear_cmd", 0.15)
        self.declare_parameter("max_yaw_cmd", 0.20)
        self.declare_parameter("xy_gain", 1.0)
        self.declare_parameter("yaw_gain", 1.0)
        self.declare_parameter("use_orientation_yaw", False)
        self.declare_parameter("publish_hz", 12.0)
        self.declare_parameter("left_twist_topic", "/L_xarm/servo_server/delta_twist_cmds")
        self.declare_parameter("right_twist_topic", "/R_xarm/servo_server/delta_twist_cmds")
        self.declare_parameter("left_command_frame", "L_link_base")
        self.declare_parameter("right_command_frame", "R_link_base")
        self.dead_zone = float(self.get_parameter("dead_zone").value)
        self.ema_alpha = float(self.get_parameter("ema_alpha").value)
        self.max_linear_cmd = float(self.get_parameter("max_linear_cmd").value)
        self.max_yaw_cmd = float(self.get_parameter("max_yaw_cmd").value)
        self.xy_gain = float(self.get_parameter("xy_gain").value)
        self.yaw_gain = float(self.get_parameter("yaw_gain").value)
        self.use_orientation_yaw = bool(self.get_parameter("use_orientation_yaw").value)
        self.publish_hz = float(self.get_parameter("publish_hz").value)
        self.left_twist_topic = str(self.get_parameter("left_twist_topic").value)
        self.right_twist_topic = str(self.get_parameter("right_twist_topic").value)
        self.left_command_frame = str(self.get_parameter("left_command_frame").value)
        self.right_command_frame = str(self.get_parameter("right_command_frame").value)

        # Gripper
        self.declare_parameter("left_gripper_service", "/L_xarm/set_gripper_position")
        self.declare_parameter("right_gripper_service", "/R_xarm/set_gripper_position")
        self.declare_parameter("gripper_open_pos", 800.0)
        self.declare_parameter("gripper_close_pos", 0.0)
        self.declare_parameter("gripper_timeout_sec", 5.0)
        self.declare_parameter("gripper_debounce_sec", 0.6)
        self.left_gripper_service = str(self.get_parameter("left_gripper_service").value)
        self.right_gripper_service = str(self.get_parameter("right_gripper_service").value)
        self.gripper_open_pos = float(self.get_parameter("gripper_open_pos").value)
        self.gripper_close_pos = float(self.get_parameter("gripper_close_pos").value)
        self.gripper_timeout_sec = float(self.get_parameter("gripper_timeout_sec").value)
        self.gripper_debounce_sec = float(self.get_parameter("gripper_debounce_sec").value)

        # Watchdog — if a hand disappears for longer than this, the arm hard-stops
        self.declare_parameter("watchdog_timeout_sec", 0.6)
        self.watchdog_timeout = float(self.get_parameter("watchdog_timeout_sec").value)

        # Latency tracing — off by default, enables benchmark data collection
        self.declare_parameter("latency_trace_enabled", False)
        self.declare_parameter("latency_trace_path", "/tmp/teleop_latency_trace.jsonl")
        self.declare_parameter("latency_trace_flush_every", 50)
        self.declare_parameter("latency_trace_sample_every", 1)
        self.latency_trace_enabled = bool(self.get_parameter("latency_trace_enabled").value)
        self.latency_trace_path = str(self.get_parameter("latency_trace_path").value)
        self.latency_trace_flush_every = int(self.get_parameter("latency_trace_flush_every").value)
        self.latency_trace_sample_every = max(
            1, int(self.get_parameter("latency_trace_sample_every").value)
        )

    def _setup_ros(self):
        """Create publishers, service clients, and open the trace file if enabled."""
        self.left_twist_pub = self.create_publisher(TwistStamped, self.left_twist_topic, 10)
        self.right_twist_pub = self.create_publisher(TwistStamped, self.right_twist_topic, 10)

        self.left_gripper_client = self.create_client(GripperMove, self.left_gripper_service)
        self.right_gripper_client = self.create_client(GripperMove, self.right_gripper_service)

        # One-shot trajectory publishers — only used at startup to move both arms
        # to a non-singular start pose before enabling Servo (see _move_to_ready_pose)
        self._left_traj_pub = self.create_publisher(
            JointTrajectory, '/L_xarm6_traj_controller/joint_trajectory', 10
        )
        self._right_traj_pub = self.create_publisher(
            JointTrajectory, '/R_xarm6_traj_controller/joint_trajectory', 10
        )

        # Servo starts in a stopped state in ROS Humble — need to call start_servo
        # before it will accept any twist commands
        self.left_start_servo_client = self.create_client(
            Trigger, '/L_xarm/servo_server/start_servo'
        )
        self.right_start_servo_client = self.create_client(
            Trigger, '/R_xarm/servo_server/start_servo'
        )

        # Servo pauses itself on joint limits and near-singularities and stays paused.
        # I call unpause periodically so the arm auto-recovers instead of staying stuck.
        self.left_unpause_client = self.create_client(
            Trigger, '/L_xarm/servo_server/unpause_servo'
        )
        self.right_unpause_client = self.create_client(
            Trigger, '/R_xarm/servo_server/unpause_servo'
        )

        self._latency_trace_file = None
        if self.latency_trace_enabled:
            trace_dir = os.path.dirname(self.latency_trace_path)
            if trace_dir:
                os.makedirs(trace_dir, exist_ok=True)
            self._latency_trace_file = open(self.latency_trace_path, "a", encoding="utf-8")
            self.get_logger().info(
                f"latency tracing enabled: path={self.latency_trace_path}, "
                f"sample_every={self.latency_trace_sample_every}, "
                f"flush_every={self.latency_trace_flush_every}"
            )

    def _init_state(self):
        """Zero out all mutable runtime state."""
        # Per-arm EMA'd command values — updated every frame by the main loop
        self.left_x_cmd = self.left_y_cmd = self.left_yaw_cmd = 0.0
        self.right_x_cmd = self.right_y_cmd = self.right_yaw_cmd = 0.0
        # Timestamps used for watchdog, publish rate-limiting, and debouncing
        self.left_last_seen = 0.0
        self.right_last_seen = 0.0
        self.last_publish_time = 0.0
        self.last_gripper_cmd_time = 0.0
        self.last_unpause_time = 0.0
        self.unpause_interval_sec = 1.0
        self._latency_trace_count = 0
        self._loop_counter = 0

    # -------------------------------------------------------------------------
    # Startup sequence
    # -------------------------------------------------------------------------

    def _move_to_ready_pose(self):
        """Move both arms to a non-singular start pose before enabling Servo.

        The xArm6 starts at all-zeros, which puts joint5 in a wrist singularity —
        Servo refuses to accept commands from that pose. Nudging joints 2, 3, and 5
        to +-40 degrees gives plenty of workspace on both sides and keeps joint3 away
        from its upper limit (which is only 0.19 rad from zero).
        """
        # [joint1, joint2, joint3, joint4, joint5, joint6] in radians
        ready = [0.0, -0.698, -0.698, 0.0, 0.698, 0.0]

        for pub, prefix in [
            (self._left_traj_pub, 'L_'),
            (self._right_traj_pub, 'R_'),
        ]:
            msg = JointTrajectory()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.joint_names = [f'{prefix}joint{i}' for i in range(1, 7)]
            pt = JointTrajectoryPoint()
            pt.positions = list(ready)
            pt.velocities = [0.0] * 6
            pt.time_from_start = RosDuration(sec=2, nanosec=0)
            msg.points = [pt]
            pub.publish(msg)
            self.get_logger().info(f'Moving {prefix}arm to ready pose...')

        self.get_logger().info('Waiting 2.5 s for arms to reach ready pose...')
        time.sleep(2.5)
        self.get_logger().info('Ready pose reached.')

    def _start_servo(self):
        """Call start_servo on both arms so they begin accepting twist commands.

        MoveIt Servo in Humble starts in a stopped state — nothing moves until
        this service is called.
        """
        for arm_name, client in [
            ('left', self.left_start_servo_client),
            ('right', self.right_start_servo_client),
        ]:
            self.get_logger().info(f"servo {arm_name}: waiting for start_servo service...")
            if not client.wait_for_service(timeout_sec=10.0):
                self.get_logger().warn(
                    f"servo {arm_name}: start_servo not available after 10 s — "
                    "is the launch file running?"
                )
                continue
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            try:
                result = future.result()
                self.get_logger().info(
                    f"servo {arm_name}: start_servo -> success={result.success} '{result.message}'"
                )
            except Exception as exc:
                self.get_logger().error(f"servo {arm_name}: start_servo failed: {exc}")

    # -------------------------------------------------------------------------
    # Main loop
    # -------------------------------------------------------------------------

    def run(self):
        cap = hands = None
        last_t = time.time()
        fps = 0.0

        try:
            time.sleep(1.0)  # give trajectory publishers time to be discovered
            self._move_to_ready_pose()
            self._start_servo()

            cap = self._open_camera()
            if cap is None:
                return

            hands = self.mp_hands.Hands(
                static_image_mode=False,
                max_num_hands=self.max_hands,
                min_detection_confidence=self.min_det,
                min_tracking_confidence=self.min_track,
                model_complexity=0,
            )

            # Dedicated capture thread — cap.read() blocks ~33 ms per frame,
            # so running it in the background means the MediaPipe loop always
            # gets the latest frame without stalling on camera delivery.
            _cap_stop = threading.Event()
            _cap_lock = threading.Lock()
            _latest_frame = [None]

            def _capture_loop():
                while not _cap_stop.is_set():
                    ok, f = cap.read()
                    if ok:
                        with _cap_lock:
                            _latest_frame[0] = f

            cap_thread = threading.Thread(target=_capture_loop, daemon=True)
            cap_thread.start()
            while _latest_frame[0] is None:
                time.sleep(0.005)

            self._publish_zero_to_both()

            while rclpy.ok():
                loop_start_ns = time.perf_counter_ns()

                with _cap_lock:
                    frame = _latest_frame[0]
                if frame is None:
                    continue
                frame_ready_ns = time.perf_counter_ns()

                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                results = hands.process(rgb)
                process_done_ns = time.perf_counter_ns()

                now = time.time()
                left_hand_lm, right_hand_lm, hand_map = self._parse_hands(results)
                left_valid = left_hand_lm is not None
                right_valid = right_hand_lm is not None

                if left_valid:
                    self.left_last_seen = now
                if right_valid:
                    self.right_last_seen = now

                self._draw_hand_overlay(frame, results, hand_map)

                left_watchdog_ok = (now - self.left_last_seen) < self.watchdog_timeout
                right_watchdog_ok = (now - self.right_last_seen) < self.watchdog_timeout

                self.left_x_cmd, self.left_y_cmd, self.left_yaw_cmd = self._update_arm_cmd(
                    left_hand_lm, self.left_x_cmd, self.left_y_cmd, self.left_yaw_cmd,
                    left_watchdog_ok,
                )
                self.right_x_cmd, self.right_y_cmd, self.right_yaw_cmd = self._update_arm_cmd(
                    right_hand_lm, self.right_x_cmd, self.right_y_cmd, self.right_yaw_cmd,
                    right_watchdog_ok,
                )

                published = self._publish_dual_arm_commands(now)
                publish_done_ns = time.perf_counter_ns()
                self._trace_latency_cycle(
                    loop_start_ns, frame_ready_ns, process_done_ns, publish_done_ns,
                    published, left_valid, right_valid,
                )

                dt = now - last_t
                if dt > 1e-6:
                    fps = 0.9 * fps + 0.1 / dt if fps > 0.0 else 1.0 / dt
                last_t = now

                self._draw_debug_overlay(
                    frame, fps, left_valid, right_valid,
                    left_watchdog_ok, right_watchdog_ok,
                )
                cv2.imshow("Teleop Hand Debug", frame)

                key = cv2.waitKeyEx(1) & 0xFF
                if key == ord("q"):
                    break
                elif key == ord("o"):
                    self._trigger_gripper_both(self.gripper_open_pos, "open")
                elif key == ord("c"):
                    self._trigger_gripper_both(self.gripper_close_pos, "close")

        except KeyboardInterrupt:
            self.get_logger().info("KeyboardInterrupt received, shutting down...")

        finally:
            self._publish_zero_to_both()
            try:
                _cap_stop.set()
                cap_thread.join(timeout=1.0)
            except Exception:
                pass
            if cap is not None:
                cap.release()
            if hands is not None:
                hands.close()
            self._close_latency_trace()
            cv2.destroyAllWindows()

    # -------------------------------------------------------------------------
    # Camera and hand tracking helpers
    # -------------------------------------------------------------------------

    def _open_camera(self):
        """Open and configure the webcam. Returns None on failure."""
        cap = cv2.VideoCapture(self.camera_index)
        cap.set(cv2.CAP_PROP_FPS, self.camera_fps)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 360)
        # Buffer size 1 ensures we always get the freshest frame
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not cap.isOpened():
            self.get_logger().error(
                f"Could not open camera index {self.camera_index}. "
                "Try --ros-args -p camera_index:=1"
            )
            return None
        return cap

    def _parse_hands(self, results):
        """Extract left/right hand landmarks from MediaPipe results.

        Returns (left_lm, right_lm, hand_map) where hand_map is a dict of
        labeled hands. I only trust MediaPipe's handedness labels for arm
        assignment — unlabeled hands get drawn but not mapped.
        """
        hand_map = {}
        if results.multi_hand_landmarks and results.multi_handedness:
            for hand_lm, hand_info in zip(
                results.multi_hand_landmarks, results.multi_handedness
            ):
                label = hand_info.classification[0].label
                if label in ("Left", "Right") and label not in hand_map:
                    hand_map[label] = hand_lm
        return hand_map.get("Left"), hand_map.get("Right"), hand_map

    def _draw_hand_overlay(self, frame, results, hand_map):
        """Draw landmarks and labels on the frame for the debug window."""
        h, w = frame.shape[:2]

        if hand_map:
            for label, hand_lm in hand_map.items():
                self.mp_draw.draw_landmarks(frame, hand_lm, self.mp_hands.HAND_CONNECTIONS)
                wrist = hand_lm.landmark[self.mp_hands.HandLandmark.WRIST]
                px, py = int(wrist.x * w), int(wrist.y * h)
                color = (0, 255, 0) if label == "Left" else (0, 200, 255)
                cv2.circle(frame, (px, py), 6, color, -1)
                tag = f"{label} -> {'L_ARM' if label == 'Left' else 'R_ARM'}"
                cv2.putText(frame, tag, (px + 10, py - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

        elif results.multi_hand_landmarks:
            # Hand detected but no handedness label — draw it but don't assign to an arm
            for hand_lm in results.multi_hand_landmarks:
                self.mp_draw.draw_landmarks(frame, hand_lm, self.mp_hands.HAND_CONNECTIONS)
                wrist = hand_lm.landmark[self.mp_hands.HandLandmark.WRIST]
                px, py = int(wrist.x * w), int(wrist.y * h)
                cv2.circle(frame, (px, py), 6, (80, 80, 80), -1)
                cv2.putText(frame, "Hand (label missing)", (px + 10, py - 10),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (80, 80, 80), 2)

    def _draw_debug_overlay(self, frame, fps, left_valid, right_valid,
                             left_watchdog_ok, right_watchdog_ok):
        """Render FPS, tracking state, and current command values onto the frame."""
        if left_valid and right_valid:
            status = "TRACKING BOTH"
        elif left_valid:
            status = "TRACKING LEFT"
        elif right_valid:
            status = "TRACKING RIGHT"
        else:
            status = "NO HAND"

        left_state = "OK" if left_valid else ("WATCHDOG" if not left_watchdog_ok else "LOST")
        right_state = "OK" if right_valid else ("WATCHDOG" if not right_watchdog_ok else "LOST")

        lines = [
            (f"Status: {status}",                                                       (0, 255, 255), 0.8),
            (f"FPS: {fps:.1f}",                                                         (255, 255, 0), 0.8),
            (f"Left tracked: {left_state}",                                             (0, 255, 0),   0.7),
            (f"Right tracked: {right_state}",                                           (0, 200, 255), 0.7),
            (f"L x/y/yaw: {self.left_x_cmd:+.3f} {self.left_y_cmd:+.3f} {self.left_yaw_cmd:+.3f}",
                                                                                        (255, 255, 255), 0.7),
            (f"R x/y/yaw: {self.right_x_cmd:+.3f} {self.right_y_cmd:+.3f} {self.right_yaw_cmd:+.3f}",
                                                                                        (255, 255, 255), 0.7),
            ("Mapping: Left->L arm, Right->R arm",                                     (255, 255, 255), 0.7),
            ("Keys: o=open  c=close  q=quit",                                           (200, 200, 200), 0.6),
        ]
        y = 30
        for text, color, scale in lines:
            cv2.putText(frame, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 2)
            y += 30

    # -------------------------------------------------------------------------
    # Command pipeline
    # -------------------------------------------------------------------------

    def _update_arm_cmd(self, hand_lm, x_cmd, y_cmd, yaw_cmd, watchdog_ok):
        """Compute the next EMA'd command for one arm.

        - Hand visible: update from raw hand position.
        - Hand just disappeared (within watchdog window): EMA decays toward zero.
        - Hand gone too long: hard-zero immediately, no EMA decay.
        """
        if hand_lm is not None:
            x_raw, y_raw, yaw_raw = self._raw_cmd_from_hand(hand_lm)
            return self._ema(x_cmd, x_raw), self._ema(y_cmd, y_raw), self._ema(yaw_cmd, yaw_raw)
        elif not watchdog_ok:
            return 0.0, 0.0, 0.0
        else:
            return self._ema(x_cmd, 0.0), self._ema(y_cmd, 0.0), self._ema(yaw_cmd, 0.0)

    def _raw_cmd_from_hand(self, hand_lm):
        """Convert wrist position to a raw (x, y, yaw) command triple.

        Camera frame -> robot frame mapping:
          camera left/right -> robot Y (lateral)
          camera up/down    -> robot Z (vertical)
          robot X (forward) -> not controlled

        Optionally derives yaw from the angle between the index and pinky MCP joints.
        """
        wrist = hand_lm.landmark[self.mp_hands.HandLandmark.WRIST]
        x_norm = wrist.x - 0.5   # positive = right in camera frame
        y_norm = 0.5 - wrist.y   # positive = up in camera frame

        x_raw = self.xy_gain * x_norm
        y_raw = self.xy_gain * y_norm
        yaw_raw = 0.0

        if self.use_orientation_yaw:
            index_mcp = hand_lm.landmark[self.mp_hands.HandLandmark.INDEX_FINGER_MCP]
            pinky_mcp = hand_lm.landmark[self.mp_hands.HandLandmark.PINKY_MCP]
            hand_angle = math.atan2(
                index_mcp.y - pinky_mcp.y,
                index_mcp.x - pinky_mcp.x,
            )
            yaw_raw = self.yaw_gain * (hand_angle / 1.57)

        x_raw = self._clamp(self._dead_zone(x_raw), -self.max_linear_cmd, self.max_linear_cmd)
        y_raw = self._clamp(self._dead_zone(y_raw), -self.max_linear_cmd, self.max_linear_cmd)
        yaw_raw = self._clamp(self._dead_zone(yaw_raw), -self.max_yaw_cmd, self.max_yaw_cmd)
        return x_raw, y_raw, yaw_raw

    def _build_twist_msg(self, frame_id, x_cmd, y_cmd, yaw_cmd):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id
        msg.twist.linear.x = 0.0    # forward/back not controlled
        msg.twist.linear.y = x_cmd  # camera left/right -> robot lateral
        msg.twist.linear.z = y_cmd  # camera up/down -> robot up/down
        msg.twist.angular.x = 0.0
        msg.twist.angular.y = 0.0
        msg.twist.angular.z = yaw_cmd
        return msg

    def _publish_dual_arm_commands(self, now):
        """Publish twist commands to both arms at the configured rate.

        Also calls unpause_servo every second so the arms auto-recover after
        hitting a joint limit or near-singularity.
        """
        if self.publish_hz <= 0.0:
            return False
        if now - self.last_publish_time < 1.0 / self.publish_hz:
            return False
        self.last_publish_time = now

        if now - self.last_unpause_time >= self.unpause_interval_sec:
            self.last_unpause_time = now
            for client in (self.left_unpause_client, self.right_unpause_client):
                if client.service_is_ready():
                    client.call_async(Trigger.Request())

        self.left_twist_pub.publish(self._build_twist_msg(
            self.left_command_frame, self.left_x_cmd, self.left_y_cmd, self.left_yaw_cmd,
        ))
        self.right_twist_pub.publish(self._build_twist_msg(
            self.right_command_frame, self.right_x_cmd, self.right_y_cmd, self.right_yaw_cmd,
        ))
        return True

    def _publish_zero_to_both(self):
        """Publish a zero-velocity command to both arms and clear the EMA state."""
        self.left_x_cmd = self.left_y_cmd = self.left_yaw_cmd = 0.0
        self.right_x_cmd = self.right_y_cmd = self.right_yaw_cmd = 0.0
        self.left_twist_pub.publish(
            self._build_twist_msg(self.left_command_frame, 0.0, 0.0, 0.0)
        )
        self.right_twist_pub.publish(
            self._build_twist_msg(self.right_command_frame, 0.0, 0.0, 0.0)
        )

    # -------------------------------------------------------------------------
    # Gripper control
    # -------------------------------------------------------------------------

    def _trigger_gripper_both(self, target_pos, action_name):
        now = time.time()
        if now - self.last_gripper_cmd_time < self.gripper_debounce_sec:
            self.get_logger().info(f"gripper {action_name}: debounced")
            return
        self.last_gripper_cmd_time = now
        self._send_gripper_request(self.left_gripper_client, target_pos, "left", action_name)
        self._send_gripper_request(self.right_gripper_client, target_pos, "right", action_name)

    def _send_gripper_request(self, client, target_pos, arm_name, action_name):
        if not client.wait_for_service(timeout_sec=0.2):
            self.get_logger().warn(f"gripper {arm_name}: service not available")
            return
        req = GripperMove.Request()
        req.pos = float(target_pos)
        req.wait = False
        req.timeout = float(self.gripper_timeout_sec)
        future = client.call_async(req)
        future.add_done_callback(
            lambda fut, arm=arm_name, action=action_name: self._on_gripper_done(fut, arm, action)
        )
        self.get_logger().info(f"gripper {arm_name}: {action_name} sent pos={target_pos:.1f}")

    def _on_gripper_done(self, future, arm_name, action_name):
        try:
            res = future.result()
            self.get_logger().info(
                f"gripper {arm_name}: {action_name} done ret={res.ret} msg={res.message}"
            )
        except Exception as exc:
            self.get_logger().error(f"gripper {arm_name}: {action_name} failed: {exc}")

    # -------------------------------------------------------------------------
    # Latency tracing
    # -------------------------------------------------------------------------

    def _trace_latency_cycle(self, loop_start_ns, frame_ready_ns, process_done_ns,
                              publish_done_ns, published, left_valid, right_valid):
        if not self.latency_trace_enabled or self._latency_trace_file is None:
            return
        self._loop_counter += 1
        if self._loop_counter % self.latency_trace_sample_every != 0:
            return
        row = {
            "loop_index": self._loop_counter,
            "loop_start_ns": int(loop_start_ns),
            "frame_ready_ns": int(frame_ready_ns),
            "process_done_ns": int(process_done_ns),
            "publish_done_ns": int(publish_done_ns),
            "published": bool(published),
            "left_tracking_valid": bool(left_valid),
            "right_tracking_valid": bool(right_valid),
        }
        self._latency_trace_file.write(json.dumps(row, separators=(",", ":")) + "\n")
        self._latency_trace_count += 1
        if self._latency_trace_count % self.latency_trace_flush_every == 0:
            self._latency_trace_file.flush()

    def _close_latency_trace(self):
        if self._latency_trace_file is None:
            return
        try:
            self._latency_trace_file.flush()
            self._latency_trace_file.close()
            self.get_logger().info(
                f"latency trace saved: rows={self._latency_trace_count} path={self.latency_trace_path}"
            )
        finally:
            self._latency_trace_file = None

    # -------------------------------------------------------------------------
    # Math utilities
    # -------------------------------------------------------------------------

    @staticmethod
    def _clamp(v, lo, hi):
        return max(lo, min(hi, v))

    def _dead_zone(self, v):
        return 0.0 if abs(v) < self.dead_zone else v

    def _ema(self, prev, raw):
        return self.ema_alpha * raw + (1.0 - self.ema_alpha) * prev


def main(args=None):
    rclpy.init(args=args)
    node = TeleopNode()
    node.run()
    node.destroy_node()
    rclpy.shutdown()
