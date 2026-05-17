# Dual-Arm Webcam Teleoperation

Control two robot arms in real time using just your hands and a webcam — no controllers, no gloves. Your left hand drives the left arm, your right hand drives the right arm. The arms follow your hand position in space and you can open/close the grippers from the keyboard.

This runs entirely in simulation by default, so you can try it without any physical hardware.

---

## What it looks like

When you run it, two windows open: RViz showing both robot arms, and a camera preview showing your hands with landmarks drawn on them. As you move your hands around in front of the webcam, the arms follow. Moving a hand left/right moves that arm laterally; moving it up/down moves the arm vertically. The preview window also shows tracking state, live command values, and FPS so you can see what the system is doing at a glance.

```
webcam → MediaPipe → teleop_node → MoveIt Servo → arms in RViz
```

Hand tracking is done with [MediaPipe Hands](https://developers.google.com/mediapipe/solutions/vision/hand_landmarker). Arm motion uses [MoveIt Servo](https://moveit.picknik.ai/main/doc/examples/realtime_servo/realtime_servo_tutorial.html), which handles real-time Cartesian control while enforcing joint limits and avoiding singularities.

**Keyboard controls**

| Key | Action |
|-----|--------|
| `o` | Open both grippers |
| `c` | Close both grippers |
| `q` | Stop and exit |

---

## Repository structure

```
dual_teleop_ws/
  src/
    dual_arm_webcam_teleop/          # the teleoperation node (this project)
      dual_arm_webcam_teleop/
        teleop_node.py               # main ROS node
    dual_arm_teleop_bringup/         # launch files
      launch/
        dual_xarm6_moveit_servo_fake.launch.py
    xarm_ros2/                       # git submodule → UFactory xArm ROS 2 driver
  autoresearch/
    collect_trace.py                 # standalone latency benchmark (no ROS needed)
    original/
      prepare.py                     # data prep for the autoresearch framework
      train.py                       # GPT training script used for latency experiments
```

`xarm_ros2` is included as a git submodule pointing to the [UFactory upstream repo](https://github.com/xArm-Developer/xarm_ros2) on the `humble` branch. It is not modified.

---

## Running it on your machine

### What you need

- **Ubuntu 22.04** (other Ubuntu versions will likely not work without changes)
- **ROS 2 Humble** — [installation guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
- **Python 3.10**
- A webcam

### 1. Clone the repo

```bash
git clone --recurse-submodules <your-repo-url> ~/code/dual_teleop_ws
cd ~/code/dual_teleop_ws
```

The `--recurse-submodules` flag fetches `xarm_ros2` and its own nested submodule (`xarm_sdk/cxx`) in one go. If you cloned without it, run `git submodule update --init --recursive` to catch up.

### 2. Install ROS dependencies

```bash
sudo apt update && sudo apt install -y \
  ros-humble-moveit \
  ros-humble-moveit-servo \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-xacro \
  python3-colcon-common-extensions
```

### 3. Set up a Python virtual environment

ROS 2 installs its own Python packages system-wide. The `--system-site-packages` flag makes sure the virtualenv can still see them.

```bash
python3 -m venv teleop-env --system-site-packages
source teleop-env/bin/activate
pip install mediapipe opencv-python numpy scipy
```

### 4. Install the xArm SDK

```bash
source teleop-env/bin/activate
pip install -r src/xarm_ros2/xarm_sdk/python/requirements.txt 2>/dev/null || true
```

### 5. Build the workspace

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

### 6. Source the workspace

Add these to your `~/.bashrc` or run them in each new terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/code/dual_teleop_ws/install/setup.bash
```

---

## Running

You need two terminals. In each one, run:

```bash
source ~/code/dual_teleop_ws/teleop-env/bin/activate
source /opt/ros/humble/setup.bash
source ~/code/dual_teleop_ws/install/setup.bash
```

**Terminal A — launch the arms and MoveIt Servo**

```bash
ros2 launch dual_arm_teleop_bringup dual_xarm6_moveit_servo_fake.launch.py add_gripper:=true
```

Wait for RViz to open and both arms to appear (about 10–15 seconds).

**Terminal B — start the teleoperation node**

```bash
ros2 run dual_arm_webcam_teleop teleop_node
```

A camera preview window opens. The node will move both arms to a safe starting pose, start the Servo loop, then begin tracking your hands.

---

## Tuning

All parameters can be overridden from the command line. The ones you're most likely to touch:

```bash
ros2 run dual_arm_webcam_teleop teleop_node --ros-args \
  -p camera_index:=1 \
  -p max_linear_cmd:=0.10 \
  -p publish_hz:=15.0
```

| Parameter | Default | What it does |
|-----------|---------|--------------|
| `camera_index` | `0` | Which webcam to use (try `1` or `2` if the default doesn't work) |
| `dead_zone` | `0.05` | How far from center your hand needs to move before the arm responds |
| `ema_alpha` | `0.25` | Motion smoothing — lower = smoother but laggier, higher = more responsive |
| `max_linear_cmd` | `0.15` | Max end-effector speed in m/s |
| `max_yaw_cmd` | `0.20` | Max wrist rotation speed in rad/s |
| `publish_hz` | `12.0` | How often commands are sent to the arms |
| `watchdog_timeout_sec` | `0.6` | How long a hand can disappear before its arm stops |
| `use_orientation_yaw` | `false` | Use hand tilt angle for wrist rotation instead of position |

---

## Latency autoresearch

One concern with webcam-based teleoperation is how long it takes from the moment a frame is captured to when a command actually reaches the arm. To understand and minimize this, I ran a small automated experiment loop — each iteration tried a different configuration change, measured the 95th-percentile end-to-end latency (camera capture → command publish), and kept the change only if it helped.

The biggest surprise was how much time `cap.read()` was eating. OpenCV's camera read blocks until the next frame arrives (~33ms at 30fps), and running it on the main thread was stalling the entire MediaPipe loop. Moving it to a dedicated background thread dropped p95 latency from ~31ms to ~16ms in one step — cutting the worst-case delay roughly in half.

![Latency autoresearch progress](autoresearch/original/latency_progress.png)

The `autoresearch/collect_trace.py` script runs the same capture+inference+publish loop as the main node but without ROS, so you can benchmark the pipeline on any machine with a webcam.

---

## Open-source references

- **xarm_ros2** — UFactory's official ROS 2 driver and MoveIt config for xArm robots  
  https://github.com/xArm-Developer/xarm_ros2  
  Used as-is; the only addition is `dual_xarm6_moveit_servo_fake.launch.py`.

- **MoveIt Servo** — real-time Cartesian velocity control, part of the MoveIt project  
  https://github.com/moveit/moveit2

- **MediaPipe Hands** — Google's hand landmark detection library  
  https://developers.google.com/mediapipe/solutions/vision/hand_landmarker

---

## Known limitations and things still to do

**Gripper control via gesture** — grippers are keyboard-only right now (`o`/`c`). The natural next step is detecting a pinch gesture (thumb tip close to index tip) directly from the landmark coordinates so you never have to touch the keyboard.

**Not tested on a real robot** — the full pipeline works in simulation, but it hasn't been validated against physical xArm hardware yet. The message format should match, but there will likely be tuning needed.

**Arm tracking gaps** — MoveIt Servo pauses itself when it hits a joint limit or near-singularity. The node calls `unpause_servo` every second to recover automatically, but there's still a brief freeze. A tighter recovery loop (or subscribing to Servo's status topic) would make this smoother.

**Depth camera support** — right now hand movement only maps to a 2D plane (lateral + vertical). A depth camera like the Intel RealSense D435 would unlock full 3D end-effector control.

**No soft workspace boundaries** — you can command an arm into a mechanically unreachable pose, which causes repeated joint-limit stops. Adding a bounding volume in the teleop node would prevent this and make the experience much less frustrating.

**Recovery when hands leave the frame** — the arm currently freezes when a hand disappears. A better behavior would be to hold the last pose briefly, then slowly drift back to the ready pose.

**Docker / reproducible environment** — setup requires juggling ROS 2, system packages, and a Python virtualenv. A Docker image would make this one command on any machine.
