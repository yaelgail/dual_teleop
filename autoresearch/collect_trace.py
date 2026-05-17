"""
Standalone latency trace collector — no ROS needed.

Runs the same camera capture + MediaPipe processing loop as teleop_node.py,
but the "publish" step is mocked so you don't need a robot. Useful for
benchmarking the pipeline on any machine with a webcam.

Writes a JSONL trace with per-loop timestamps:
    loop_start_ns  -> frame_ready_ns   = time waiting for a frame
    frame_ready_ns -> process_done_ns  = MediaPipe inference time
    process_done_ns -> publish_done_ns = publish gate check

Usage:
    python autoresearch/collect_trace.py --duration 120 --out /tmp/trace.jsonl
"""

import argparse
import json
import sys
import time
import math
import threading

import cv2
import mediapipe as mp

# Default parameter values — keep these in sync with teleop_node.py's
# declare_parameter() calls so the trace reflects real operating conditions.
_DEFAULTS = {
    "camera_index": 0,
    "camera_fps": 30.0,
    "min_detection_confidence": 0.6,
    "min_tracking_confidence": 0.6,
    "max_num_hands": 2,
    "publish_hz": 12.0,
    "ema_alpha": 0.25,
    "dead_zone": 0.05,
    "max_linear_cmd": 0.15,
    "max_yaw_cmd": 0.20,
    "xy_gain": 1.0,
    "yaw_gain": 1.0,
    "use_orientation_yaw": False,
}


def _default(name):
    return _DEFAULTS[name]


# ---------------------------------------------------------------------------
# Control pipeline — mirrors TeleopNode._raw_cmd_from_hand and _ema exactly
# so the trace reflects the same computation that runs on the real robot.
# ---------------------------------------------------------------------------

def _raw_cmd_from_hand(hand_lm, mp_hands, xy_gain, dead_zone, max_linear_cmd,
                        max_yaw_cmd, yaw_gain, use_orientation_yaw):
    wrist = hand_lm.landmark[mp_hands.HandLandmark.WRIST]
    x_norm = wrist.x - 0.5
    y_norm = 0.5 - wrist.y
    x_raw = xy_gain * x_norm
    y_raw = xy_gain * y_norm
    yaw_raw = 0.0

    if use_orientation_yaw:
        index_mcp = hand_lm.landmark[mp_hands.HandLandmark.INDEX_FINGER_MCP]
        pinky_mcp = hand_lm.landmark[mp_hands.HandLandmark.PINKY_MCP]
        hand_angle = math.atan2(
            index_mcp.y - pinky_mcp.y,
            index_mcp.x - pinky_mcp.x,
        )
        yaw_raw = yaw_gain * (hand_angle / 1.57)

    def _dz(v):
        return 0.0 if abs(v) < dead_zone else v

    def _clamp(v, lo, hi):
        return max(lo, min(hi, v))

    return (
        _clamp(_dz(x_raw), -max_linear_cmd, max_linear_cmd),
        _clamp(_dz(y_raw), -max_linear_cmd, max_linear_cmd),
        _clamp(_dz(yaw_raw), -max_yaw_cmd, max_yaw_cmd),
    )


def _ema(prev, raw, alpha):
    return alpha * raw + (1.0 - alpha) * prev


# ---------------------------------------------------------------------------
# Collector
# ---------------------------------------------------------------------------

def collect(
    duration_s: float,
    out_path: str,
    camera_index: int,
    camera_fps: float,
    min_det: float,
    min_track: float,
    max_hands: int,
    publish_hz: float,
    ema_alpha: float,
    dead_zone: float,
    max_linear_cmd: float,
    max_yaw_cmd: float,
    xy_gain: float,
    yaw_gain: float,
    use_orientation_yaw: bool,
) -> int:
    """Run the capture+process+mock-publish loop for duration_s seconds.

    Returns the number of rows written.
    """
    mp_hands_mod = mp.solutions.hands

    cap = cv2.VideoCapture(camera_index)
    cap.set(cv2.CAP_PROP_FPS, camera_fps)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 360)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

    if not cap.isOpened():
        print(f"ERROR: Could not open camera index {camera_index}.", file=sys.stderr)
        print("Try --camera 1 or --camera 2.", file=sys.stderr)
        sys.exit(1)

    hands = mp_hands_mod.Hands(
        static_image_mode=False,
        max_num_hands=max_hands,
        min_detection_confidence=min_det,
        min_tracking_confidence=min_track,
        model_complexity=0,
    )

    # Same dedicated capture thread pattern as teleop_node.py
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

    left_x_cmd = left_y_cmd = left_yaw_cmd = 0.0
    right_x_cmd = right_y_cmd = right_yaw_cmd = 0.0
    last_publish_time = 0.0
    publish_interval = 1.0 / publish_hz if publish_hz > 0 else float("inf")

    rows_written = 0
    loop_index = 0
    deadline = time.monotonic() + duration_s

    print(f"Collecting for {duration_s:.0f} s -> {out_path}", flush=True)

    with open(out_path, "w", encoding="utf-8") as f:
        while time.monotonic() < deadline:
            loop_start_ns = time.perf_counter_ns()

            with _cap_lock:
                frame = _latest_frame[0]
            if frame is None:
                continue
            frame_ready_ns = time.perf_counter_ns()

            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            results = hands.process(rgb)
            process_done_ns = time.perf_counter_ns()

            left_tracking_valid = False
            right_tracking_valid = False
            now = time.monotonic()
            left_hand_lm = right_hand_lm = None

            if results.multi_hand_landmarks and results.multi_handedness:
                hand_map = {}
                for hand_lm, hand_info in zip(
                    results.multi_hand_landmarks, results.multi_handedness
                ):
                    label = hand_info.classification[0].label
                    if label in ("Left", "Right") and label not in hand_map:
                        hand_map[label] = hand_lm
                left_hand_lm = hand_map.get("Left")
                right_hand_lm = hand_map.get("Right")
                left_tracking_valid = left_hand_lm is not None
                right_tracking_valid = right_hand_lm is not None

            # Mirror the EMA control pipeline from teleop_node.py
            if left_hand_lm is not None:
                lx, ly, lyaw = _raw_cmd_from_hand(
                    left_hand_lm, mp_hands_mod,
                    xy_gain, dead_zone, max_linear_cmd, max_yaw_cmd, yaw_gain,
                    use_orientation_yaw,
                )
                left_x_cmd = _ema(left_x_cmd, lx, ema_alpha)
                left_y_cmd = _ema(left_y_cmd, ly, ema_alpha)
                left_yaw_cmd = _ema(left_yaw_cmd, lyaw, ema_alpha)
            else:
                left_x_cmd = _ema(left_x_cmd, 0.0, ema_alpha)
                left_y_cmd = _ema(left_y_cmd, 0.0, ema_alpha)
                left_yaw_cmd = _ema(left_yaw_cmd, 0.0, ema_alpha)

            if right_hand_lm is not None:
                rx, ry, ryaw = _raw_cmd_from_hand(
                    right_hand_lm, mp_hands_mod,
                    xy_gain, dead_zone, max_linear_cmd, max_yaw_cmd, yaw_gain,
                    use_orientation_yaw,
                )
                right_x_cmd = _ema(right_x_cmd, rx, ema_alpha)
                right_y_cmd = _ema(right_y_cmd, ry, ema_alpha)
                right_yaw_cmd = _ema(right_yaw_cmd, ryaw, ema_alpha)
            else:
                right_x_cmd = _ema(right_x_cmd, 0.0, ema_alpha)
                right_y_cmd = _ema(right_y_cmd, 0.0, ema_alpha)
                right_yaw_cmd = _ema(right_yaw_cmd, 0.0, ema_alpha)

            # Mock publish: same gate logic as _publish_dual_arm_commands
            published = False
            if now - last_publish_time >= publish_interval:
                last_publish_time = now
                published = True

            publish_done_ns = time.perf_counter_ns()

            row = {
                "loop_index": loop_index,
                "loop_start_ns": int(loop_start_ns),
                "frame_ready_ns": int(frame_ready_ns),
                "process_done_ns": int(process_done_ns),
                "publish_done_ns": int(publish_done_ns),
                "published": published,
                "left_tracking_valid": left_tracking_valid,
                "right_tracking_valid": right_tracking_valid,
            }
            f.write(json.dumps(row, separators=(",", ":")) + "\n")
            rows_written += 1
            loop_index += 1

            if rows_written % 300 == 0:
                elapsed = duration_s - (deadline - time.monotonic())
                fps = rows_written / elapsed if elapsed > 0 else 0
                print(
                    f"  {elapsed:.0f}/{duration_s:.0f}s  rows={rows_written}  fps={fps:.1f}",
                    flush=True,
                )

    _cap_stop.set()
    cap_thread.join(timeout=1.0)
    cap.release()
    hands.close()
    print(f"Done. rows_written={rows_written}", flush=True)
    return rows_written


def main():
    p = argparse.ArgumentParser(description="Collect teleop latency trace (no ROS needed).")
    p.add_argument("--duration", type=float, default=120.0,
                   help="Collection duration in seconds (default: 120)")
    p.add_argument("--out", default="/tmp/teleop_latency_trace.jsonl",
                   help="Output JSONL path")
    p.add_argument("--camera", type=int, default=_default("camera_index"),
                   help="Camera device index")

    # All tunable params mirror teleop_node.py so you can test specific configs.
    # For experiments, change the defaults in teleop_node.py — not these flags.
    p.add_argument("--fps",               type=float, default=_default("camera_fps"))
    p.add_argument("--min-det",           type=float, default=_default("min_detection_confidence"))
    p.add_argument("--min-track",         type=float, default=_default("min_tracking_confidence"))
    p.add_argument("--max-hands",         type=int,   default=_default("max_num_hands"))
    p.add_argument("--publish-hz",        type=float, default=_default("publish_hz"))
    p.add_argument("--ema-alpha",         type=float, default=_default("ema_alpha"))
    p.add_argument("--dead-zone",         type=float, default=_default("dead_zone"))
    p.add_argument("--max-linear-cmd",    type=float, default=_default("max_linear_cmd"))
    p.add_argument("--max-yaw-cmd",       type=float, default=_default("max_yaw_cmd"))
    p.add_argument("--xy-gain",           type=float, default=_default("xy_gain"))
    p.add_argument("--yaw-gain",          type=float, default=_default("yaw_gain"))
    p.add_argument("--use-orientation-yaw", action="store_true",
                   default=_default("use_orientation_yaw"))
    args = p.parse_args()

    collect(
        duration_s=args.duration,
        out_path=args.out,
        camera_index=args.camera,
        camera_fps=args.fps,
        min_det=args.min_det,
        min_track=args.min_track,
        max_hands=args.max_hands,
        publish_hz=args.publish_hz,
        ema_alpha=args.ema_alpha,
        dead_zone=args.dead_zone,
        max_linear_cmd=args.max_linear_cmd,
        max_yaw_cmd=args.max_yaw_cmd,
        xy_gain=args.xy_gain,
        yaw_gain=args.yaw_gain,
        use_orientation_yaw=args.use_orientation_yaw,
    )


if __name__ == "__main__":
    main()
