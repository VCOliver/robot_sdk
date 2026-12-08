# Testing & Deployment Guide (`robot_sdk`)

This guide covers all three verification stages for `robot_sdk`:
1. **Offline Unit Tests** (`CTest` + `MockTransport`, zero live ROS 2 runtime or Gazebo).
2. **Gazebo Harmonic Simulations** (`limo_ppe` and `bluerov2_ppe` on **ROS 2 Jazzy**, `fish` shell).
3. **Physical AgileX LIMO Deployment** (`agx`, **Ubuntu 20.04 + ROS 2 Foxy**, `bash` shell).

---

## 1. Offline Unit Tests (`CTest` + `MockTransport`)

All unit tests run entirely in memory using `robot_sdk::MockTransport`. They require ROS 2 development libraries installed to compile `librobot_sdk.so`, but require **no** running ROS 2 nodes, DDS discovery, Gazebo, or hardware.

`CMakeLists.txt` registers three `CTest` suites when `BUILD_TESTING=ON` (default):
- `test_transport_and_modules`
- `test_robots_and_factory`
- `test_motion_controller`

### Local Machine (`fish` shell, ROS 2 Jazzy)

```fish
cd /home/vcoliver/Documents/ENIB/SXA/PPE/robot_sdk
bass source /opt/ros/jazzy/setup.bash

cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

### Physical AgileX LIMO `agx` (`bash` shell, ROS 2 Foxy)

```bash
source /opt/ros/foxy/setup.bash
source ~/limo_ros2_ws/install/setup.bash

cd ~/robot_sdk
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

---

## 2. Testing with Gazebo Harmonic (`limo_ppe` & `bluerov2_ppe`) on ROS 2 Jazzy (`fish` shell)

Before launching any simulation example, build `robot_sdk`:

```fish
cd /home/vcoliver/Documents/ENIB/SXA/PPE/robot_sdk
bass source /opt/ros/jazzy/setup.bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
```

### 2.1 AgileX LIMO Simulation (`limo_ppe`)

1. **Terminal 1 — Launch Gazebo Harmonic (`limo_ppe`):**
   ```fish
   cd /home/vcoliver/Documents/ENIB/SXA/PPE/limo_ppe
   bass source /opt/ros/jazzy/setup.bash
   bass source install/setup.bash
   ros2 launch limo_ppe sim.launch.py
   # Or headless (no GUI):
   # ros2 launch limo_ppe sim.launch.py headless:=true
   ```

2. **Terminal 2 — Run `robot_sdk` demos against `limo_ppe`:**
   LIMO is the default target; pass `--sim` so `LimoConfig::odom_topic` uses Gazebo's `/odom` instead of the physical hardware default `/wheel/odom`:
   ```fish
   cd /home/vcoliver/Documents/ENIB/SXA/PPE/robot_sdk
   bass source /opt/ros/jazzy/setup.bash

   # Mode A: Direct velocity commands + safe stop
   ./build/velocity_demo --sim

   # Mode B: Closed-loop navigation (moveDistance, turnAngle, goTo, followWaypoints)
   ./build/waypoint_demo --sim

   # Interactive keyboard teleoperation + live odometry/LiDAR readout
   ./build/teleop_demo --sim

   # Gentle myCobot 280 M5 arm + gripper scripted sequence (Joint 2 locked at 0 deg)
   ./build/arm_demo --sim

   # Interactive myCobot 280 M5 arm + gripper keyboard teleop (use --fr for AZERTY, --lock-j2 for safety)
   ./build/arm_teleop_demo --sim --fr --lock-j2
   ```

### 2.2 BlueROV2 Underwater Simulation (`bluerov2_ppe`)

1. **Terminal 1 — Launch Gazebo Harmonic (`bluerov2_ppe`):**
   ```fish
   cd /home/vcoliver/Documents/ENIB/SXA/PPE/bluerov2_ppe
   bass source /opt/ros/jazzy/setup.bash
   bass source install/setup.bash
   ros2 launch bluerov2_ppe_sim bluerov2_pool.launch.py
   # Or headless (no GUI):
   # ros2 launch bluerov2_ppe_sim bluerov2_pool.launch.py gui:=false
   ```

2. **Terminal 2 — Run `robot_sdk` demos against `bluerov2_ppe`:**
   ```fish
   cd /home/vcoliver/Documents/ENIB/SXA/PPE/robot_sdk
   bass source /opt/ros/jazzy/setup.bash

   # Mode A: 6-DOF direct velocity & thruster mixing
   ./build/velocity_demo --bluerov2

   # Mode B: 3D closed-loop waypoints & depth/yaw control
   ./build/waypoint_demo --bluerov2

   # Interactive 6-DOF keyboard teleoperation + Ping360 sonar/IMU/odom readout
   ./build/teleop_demo --bluerov2
   ```

### 2.3 Mandatory Gazebo Cleanup Reminder

After stopping **any** Gazebo simulation or headless test, always check for and terminate lingering `gz sim` background processes so stale servers do not remain on the default `GZ_PARTITION` and cause GUI crashes (such as duplicate `sun` light segfaults) on subsequent launches:

```fish
pkill -f "gz sim"
ps aux | grep -iE "gz |ruby.*gz|gazebo"
```

---

## 3. Deploying & Testing on the Physical AgileX LIMO (`agx`, Ubuntu 20.04 + ROS 2 Foxy)

### 3.1 Transferring `robot_sdk/` from Your Local PC (`fish` shell)

Transfer the repository cleanly (excluding local `build/` artifacts):

```fish
# Using rsync (recommended for incremental updates):
rsync -av --exclude='build/' --exclude='.git/' \
    /home/vcoliver/Documents/ENIB/SXA/PPE/robot_sdk/ agx:~/robot_sdk/

# Or using scp:
scp -r /home/vcoliver/Documents/ENIB/SXA/PPE/robot_sdk agx:~/
```

### 3.2 Building on `agx` (`bash` shell, ROS 2 Foxy)

SSH into `agx`. If prompted `ros: noetic(1) foxy(2) ?`, enter **`2`** for **ROS 2 Foxy**:

```bash
ssh agx
source /opt/ros/foxy/setup.bash
source ~/limo_ros2_ws/install/setup.bash

cd ~/robot_sdk
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

### 3.3 Checking Hardware State & Launching `limo_base`

1. Check what nodes and topics are already running before launching duplicate drivers:
   ```bash
   ros2 node list
   ros2 topic list -t
   ```

2. If the base driver is not running yet, launch either the base driver alone, full bringup (base + YDLIDAR + static TFs), or full bringup with the myCobot 280 M5 arm in a dedicated sourced terminal:
   ```bash
   ros2 launch limo_base limo_base.launch.py
   # Or full bringup (base + LiDAR + static TFs):
   # ros2 launch limo_base limo_start.launch.py
   # Or full bringup including the myCobot 280 M5 arm driver (arm_mode:=service default):
   # ros2 launch limo_base limo_all.launch.py
   # Or legacy slider mode:
   # ros2 launch limo_base limo_all.launch.py arm_mode:=slider
   ```
   To run a myCobot 280 M5 driver standalone (without launching the full stack):
   ```bash
   # Default Service mode (Cartesian coords + joint angles + gripper):
   ros2 run mycobot_280 listen_real_service --ros-args -p port:=/dev/ttyACM0 -p baud:=115200
   # Or legacy slider mode:
   # ros2 run mycobot_280 slider_control_adaptive_gripper --ros-args -p port:=/dev/ttyACM0 -p baud:=115200
   ```

3. Inspect `/limo_status` to check battery voltage, error code (`0` = OK), and chassis steering mode (`motion_mode`):
   ```bash
   ros2 topic echo /limo_status | head -n 10
   ```
   *(Note: ROS 2 Foxy does **not** support `--once`; use `| head -n 10` or press `Ctrl+C`.)*

   | `motion_mode` | Hardware Mode | Chassis LEDs | Matching SDK Behavior |
   | :---: | :--- | :--- | :--- |
   | `0` | **4-Wheel Differential** (`MODE_FOUR_DIFF`) | Yellow | Front wheels locked straight; auto-detected by `LimoRobot` -> `DiffDriveStrategy` (can spin in place). |
   | `1` | **Ackermann** (`MODE_ACKERMANN`) | Green | Front wheels steer like a car; auto-detected by `LimoRobot` from `/limo_status` when built with `limo_msgs` -> `AckermannStrategy` (`min_ackermann_linear_speed = 0.20 m/s`). |
   | `2` | **Mecanum** (`MODE_MCNAMU`) | — | Omnidirectional; requires `use_mcnamu:=true` on launch. |

   To switch physically between `0` (DiffDrive) and `1` (Ackermann), pull out and twist the two front chassis locking latches until the LEDs change to **yellow** (`0`) or **green** (`1`), then re-check `/limo_status`.

### 3.4 Safe Dry-Run Verification (Before Putting the Robot on the Floor)

Place the LIMO on a stand (wheels off the ground) or monitor `/cmd_vel` in a second sourced terminal on `agx` while running a demo:

```bash
# Terminal 2 on agx (sourced with Foxy + limo_ros2_ws):
ros2 topic echo /cmd_vel
```

Verify that velocity commands appear cleanly on `/cmd_vel` and immediately return to `0.0` when you press `Ctrl+C` or when the demo finishes.

### 3.5 Running Demos on the Physical LIMO (`agx`)

Because AgileX LIMO is the default robot, `LimoConfig::odom_topic` defaults to **`"/wheel/odom"`**, and `LimoRobot` automatically detects `Ackermann` vs. `DiffDrive` from `/limo_status` (when built with `limo_msgs` sourced), physical hardware works **out of the box** without extra flags:

```bash
# Ensure at least 1.5 m of clear floor space!

# 1. Mode A direct velocity demo (uses /wheel/odom and auto-detects steering mode)
./build/velocity_demo

# 2. Keyboard teleop (AZERTY layout with --fr; auto-detects Ackermann/Diff from /limo_status)
./build/teleop_demo --fr

# 3. Mode B closed-loop waypoint demo (auto-detects Ackermann/Diff from /limo_status)
./build/waypoint_demo

# Optional manual overrides (disables /limo_status auto-detection):
# When Mecanum wheels are mounted and limo_base is launched with use_mcnamu:=true:
# ./build/velocity_demo --strafe
# ./build/waypoint_demo --strafe
# ./build/teleop_demo --strafe --fr
```

#### Testing the myCobot 280 M5 Arm on Physical `agx`

Ensure the workspace above the LIMO is clear before running arm demos. Both arm executables default to `ArmCommandMode::Service` in **Cartesian coordinates mode** (matching `mycobot_280 listen_real_service` launched by `limo_all.launch.py` with `arm_mode:=service`):

```bash
# Launch the arm driver via limo_all.launch.py (arm_mode:=service is the default)
ros2 launch limo_base limo_all.launch.py
# Or explicitly select legacy slider mode:
# ros2 launch limo_base limo_all.launch.py arm_mode:=slider

# In another sourced terminal:
# 1. Default Cartesian coordinates demo (reads /get_coords, gentle +20 mm X / -20 mm Z Linear offsets, gripper cycle, goHome)
./build/arm_demo

# 2. Optional joint-space demo (still uses Service mode; locks Joint 2 at 0 deg)
./build/arm_demo --joints

# 3. Interactive arm + gripper keyboard teleop (starts in Cartesian Coords; press 'm' to toggle Coords <-> Joints; --fr for AZERTY)
./build/arm_teleop_demo --fr
# Add --joints to start in Joint mode, --lock-j2 to lock Joint 2 at 0 deg, or --slider for legacy slider_control_adaptive_gripper
```

Press `Ctrl+C` (or `q` / `a` in `arm_teleop_demo`) at any time to stop immediately while **holding the arm's current position**.

Press `Ctrl+C` at any time to trigger `Ros2Transport`'s safe-stop sequence (cancels active control loops and publishes zero `/cmd_vel` before DDS shutdown).

### 3.6 Troubleshooting Checklist (`agx`)

- **`ros2 topic list` shows topics, but `ros2 topic echo` or `robot_sdk` receives nothing:**
  Check that every terminal on `agx` has the exact same DDS environment variables configured in `~/.bashrc`:
  ```bash
  export ROS_DOMAIN_ID=0
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export ROS_LOCALHOST_ONLY=1
  ```
  Restart the ROS 2 CLI daemon if topics appear stale:
  ```bash
  ros2 daemon stop && ros2 daemon start
  ```
- **Robot does not move when `/cmd_vel` is published:**
  - Check `/limo_status`: confirm `error_code == 0`, sufficient `battery_voltage`, and `control_mode` accepts ROS commands (check the physical mode/RC switch on the LIMO).
  - Verify the USB-serial device exists: `ls -l /dev/ttylimo`.
- **Ackermann turns fail to rotate the robot (`motion_mode == 1`):**
  - Confirm `robot_sdk` was built after sourcing `~/limo_ros2_ws/install/setup.bash` (so `limo_msgs` was found and `/limo_status` auto-detection is active), or set `LimoConfig::kinematics = KinematicsType::Ackermann` in C++ so `AckermannStrategy` and `LimoRobot` pair steering commands with `min_ackermann_linear_speed` (`0.20 m/s`).
- **`limo_base` watchdog stops the robot during Mode A holds:**
  - `limo_base` expects `/cmd_vel` updates at ~10 Hz. Mode A (`setVelocity`) does not run an internal SDK timer by design; re-publish at 10 Hz in your loop (like `teleop_demo`) or use Mode B (`MotionController`, which runs at 20 Hz).
