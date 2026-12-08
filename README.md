# `robot_sdk` — ROS-Agnostic C++17 Robotics SDK

`robot_sdk` is a standalone, modular C++17 shared library (`librobot_sdk.so`) for controlling heterogeneous robots—ground vehicles (**AgileX LIMO** in differential-drive and Ackermann modes, plus optional myCobot 280 M5 arm) and underwater vehicles (**BlueROV2** 6-DOF)—alongside composable sensors (2D LiDAR / Ping360 Sonar, IMU, Camera, Joint States).

It is designed around **PIMPL + Hexagonal Architecture** so external C++ applications (such as research codebases or student/professor projects) can link against `robot_sdk::robot_sdk` with **zero ROS 2 headers**, **zero `rclcpp` include paths**, and **deterministic safe-stop handling on exit and `Ctrl+C`**.

![Architecture Overview](docs/diagrams/architecture_overview.png)

---

## Key Features

- **Zero ROS 2 Header Leakage:** Public headers under [`include/robot_sdk/`](include/robot_sdk/robot_sdk.hpp) expose pure C++17 types (`Pose3D`, `Twist`, `Odometry`, `LaserScan`, `ImuData`, `ImageData`, `JointState`, `ArmCoords`, `ArmCoordLimits`). All `rclcpp` and ROS 2 message headers are isolated inside `Ros2Transport` via PIMPL and linked `PRIVATE` into `librobot_sdk.so`.
- **Dual ROS 2 Compatibility:** Compiles cleanly on both **ROS 2 Jazzy** (Ubuntu 24.04 + Gazebo Harmonic) and **ROS 2 Foxy** (Ubuntu 20.04 on the physical AgileX LIMO `agx`).
- **Two Control Modes:**
  - **Mode A (Direct Velocity):** Immediate, safety-clamped `robot->setVelocity(Twist)` with no artificial SDK watchdog.
  - **Mode B (Closed-Loop Goals & Waypoints):** `MotionController` running a 20 Hz closed-loop controller (`moveDistance`, `turnAngle`, `goTo`, `followWaypoints`) in both **blocking** and **non-blocking `*Async`** (`std::future<MotionResult>`) forms, backed by interchangeable `IMotionStrategy` implementations (`DiffDriveStrategy`, `AckermannStrategy`, `Holonomic3DStrategy`).
- **Guaranteed Safe Stop on `Ctrl+C` and Exit:** `Ros2Transport` disables `rclcpp`'s default signal handler so `SIGINT`/`SIGTERM` cancels active motion loops and flushes zero velocity/thruster commands while DDS is still live; RAII destructors guarantee the same on normal exit.
- **Composable Modules:** Attach `LidarModule`, `ImuModule`, `CameraModule`, `JointStateModule`, `ArmModule` (defaulting to `ArmCommandMode::Service` with Cartesian `setCoords`/`getCoords` and joint-space `setJointPositionsDeg`/`getJointPositionsDeg`), or custom `SensorModule<T>` subclasses dynamically to any `IRobot`.
- **Offline Unit Testing:** `MockTransport` enables deterministic in-memory unit testing via `CTest` with no live ROS 2 graph or Gazebo instance.
- **Extensible Outside the Repo:** Configure `GenericRobot`, subclass `IRobot` + register in `RobotFactory`, subclass `SensorModule<T>`, or opt into `<robot_sdk/ros2_native.hpp>` (`robot_sdk::ros2_native`) for custom ROS 2 messages.

---

## Quick Start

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
# Connect via SSH and select 2 (ROS 2 Foxy) if prompted
source /opt/ros/foxy/setup.bash
source ~/limo_ros2_ws/install/setup.bash

cd ~/robot_sdk
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

---

## Minimal Example (Mode A + Mode B Blocking & Async)

```cpp
#include <iostream>
#include <robot_sdk/robot_sdk.hpp>

int main() {
    auto transport = std::make_shared<robot_sdk::Ros2Transport>();
    robot_sdk::LimoConfig cfg;
    cfg.odom_topic = "/odom"; // Omit for physical LIMO (defaults to "/wheel/odom")
    robot_sdk::LimoRobot limo(transport, cfg);

    // Mode A: Direct safety-clamped velocity command
    limo.setVelocity(robot_sdk::Twist{{0.20, 0.0, 0.0}, {0.0, 0.0, 0.0}});

    // Mode B: Closed-loop blocking + non-blocking async control
    robot_sdk::MotionController ctrl(limo);
    robot_sdk::MotionParams params;
    params.linear_speed = 0.25;

    auto res = ctrl.moveDistance(1.0, params); // Blocking
    std::cout << "Move 1m: " << robot_sdk::toString(res) << "\n";

    auto future = ctrl.goToAsync(robot_sdk::Pose3D::from2D(1.0, 1.0, 0.0), params);
    std::cout << "Async goTo: " << robot_sdk::toString(future.get()) << "\n";
    // myCobot 280 M5 arm is attached by default in ArmCommandMode::Service
    if (auto coords = limo.arm()->getCoords()) {
        coords->x += 20.0;
        limo.arm()->setCoords(*coords, 25, robot_sdk::ArmMoveMode::Linear);
    }

    return 0; // RAII stops the robot and shuts down ROS 2 cleanly
}
```

---

## Directory Layout

```text
robot_sdk/
├── CMakeLists.txt
├── README.md
├── cmake/
│   └── robot_sdkConfig.cmake.in       # find_package(robot_sdk) export config
├── docs/
│   ├── Robot_SDK_Architecture.md      # Full architecture & design reference
│   ├── Integration_Guide.md           # Linking & extending robot_sdk in external C++ apps
│   ├── Testing_Guide.md               # CTest offline, Gazebo Harmonic, and physical LIMO (`agx`)
│   └── diagrams/                      # PNG & SVG architecture, class, and sequence diagrams
├── include/robot_sdk/
│   ├── robot_sdk.hpp                  # Pure C++17 umbrella header (zero ROS 2 headers)
│   ├── types.hpp                      # Domain types (Pose3D, Twist, LaserScan, MotionParams, ...)
│   ├── transport.hpp                  # ITransport port, Ros2Transport (PIMPL), MockTransport
│   ├── modules.hpp                    # IModule, SensorModule<T>, Lidar/Imu/Camera/JointState/Arm
│   ├── robot.hpp                      # IRobot, LimoRobot, BlueRov2Robot, GenericRobot
│   ├── robot_factory.hpp              # RobotFactory runtime registry & typed builders
│   ├── motion_controller.hpp          # MotionController (blocking/async) & IMotionStrategy
│   └── ros2_native.hpp                # Optional escape hatch (NOT included by robot_sdk.hpp)
├── src/
│   ├── transport/                     # ros2_transport.cpp (only file including rclcpp) & mock_transport.cpp
│   ├── modules/                       # Sensor & manipulator module implementations
│   ├── robots/                        # Robot implementations & factory
│   └── control/                       # MotionController & DiffDrive/Ackermann/Holonomic3D strategies
├── examples/                          # Built when BUILD_EXAMPLES=ON (default)
└── tests/                             # CTest unit tests built when BUILD_TESTING=ON (default)
```

---

## Examples

All examples are built into `build/` when `BUILD_EXAMPLES=ON` (enabled by default):

| Executable | Source | Description |
| :--- | :--- | :--- |
| `velocity_demo` | `examples/velocity_demo.cpp` | Mode A direct velocity control (LIMO default, `--sim`, `--strafe`, `--bluerov2`) and safe stop. |
| `waypoint_demo` | `examples/waypoint_demo.cpp` | Mode B closed-loop navigation (`moveDistance`, `turnAngle`, `goTo`, `followWaypoints`, live 0.5 s odometry, `--sim`, `--strafe`, `--bluerov2`) with automatic `/limo_status` detection. |
| `teleop_demo` | `examples/teleop_demo.cpp` | Interactive keyboard teleoperation with live odometry/sensor readout (LIMO default, `--sim`, `--bluerov2`, `--strafe`, `--fr`). |
| `arm_demo` | `examples/arm_demo.cpp` | Gentle myCobot 280 M5 sequence: `ArmCommandMode::Service` Cartesian coords default (`--coords`), optional `--joints` (Joint 2 locked at `0°`), `--sim`, or `--slider`, plus gripper cycle. |
| `arm_teleop_demo` | `examples/arm_teleop_demo.cpp` | Interactive myCobot 280 M5 & gripper teleop: Cartesian coords default with live `m` toggle (`Coords <-> Joints`), `--joints`, `--fr` AZERTY, `--sim`, `--slider`, `--lock-j2`. |
| `drive_and_grab_demo` | `examples/drive_and_grab_demo.cpp` | End-to-end mobile manipulation: drives LIMO from start `(0, 0)` to `(x, y)` and moves the myCobot arm to `(arm_x, arm_y, arm_z)` to grab an object (`--base-x`, `--base-y`, `--arm-x`, `--arm-y`, `--arm-z`, `--absolute`, `--sim`). |
| `external_extension_demo` | `examples/external_extension_demo.cpp` | Demonstrates custom `IRobot`, `RobotFactory::registerRobot`, and custom `SensorModule<T>` extension patterns. |

---

## Documentation

- **[Architecture & Design Reference](docs/Robot_SDK_Architecture.md)** — Layering, design patterns, threading model, safe-stop sequence, topic mappings, and thruster mixing matrix.
- **[External C++ Integration Guide](docs/Integration_Guide.md)** — How to install, link (`find_package`, `add_subdirectory`, or `g++`/`Makefile`), and extend `robot_sdk` from an external C++ codebase without ROS 2 headers.
- **[Testing & Deployment Guide](docs/Testing_Guide.md)** — Step-by-step instructions for offline `CTest` unit tests, Gazebo Harmonic (`limo_ppe` & `bluerov2_ppe`), and deploying to the physical AgileX LIMO (`agx`).
