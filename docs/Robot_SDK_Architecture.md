# `robot_sdk` — C++17 Architecture & Implementation Reference

> **Target Platform:** Linux C++17 shared library (`librobot_sdk.so`) built via CMake  
> **ROS 2 Compatibility:** **ROS 2 Foxy** (Ubuntu 20.04 on physical AgileX LIMO `agx` + myCobot 280 M5) & **ROS 2 Jazzy** (Ubuntu 24.04 + Gazebo Harmonic simulations `limo_ppe` and `bluerov2_ppe`)  
> **Primary Goal:** Provide a clean, extensible, ROS-agnostic C++17 SDK that external C++ applications (including professor/research codebases) can link against without ever including `rclcpp` or ROS 2 message headers.

---

## 1. Overview & Design Goals

The `robot_sdk` library evolves the single-file prototype in `Cpp/robot_demo.cpp` into a modular C++17 library capable of controlling heterogeneous robots—ground vehicles (AgileX LIMO in 4-wheel differential, Ackermann, or Mecanum mode) and underwater vehicles (BlueROV2 6-DOF)—along with optional sensors (2D LiDAR, Ping360 Sonar, IMU, RGB/Depth Camera, Joint States) and manipulators (Elephant Robotics myCobot 280 M5 arm + adaptive gripper).

### Key Requirements

| Requirement | Architectural Solution |
| :--- | :--- |
| **Zero ROS 2 header leakage** into external/professor C++ code | **PIMPL** inside `Ros2Transport` + pure C++17 domain types in `<robot_sdk/types.hpp>` |
| **Dual ROS 2 Foxy & Jazzy compatibility** | Standard C++17 only; SFINAE-guarded `rclcpp::InitOptions` signal flags and CMake `robot_sdk_link_ros2_pkg` helper; optional `limo_msgs` (`ROBOT_SDK_HAS_LIMO_MSGS`) and `mycobot_interfaces` (`ROBOT_SDK_HAS_MYCOBOT_INTERFACES`) auto-detection |
| **Two control modes** (direct velocity + closed-loop goals/waypoints) | **Mode A**: direct `robot->setVelocity(Twist)` (no watchdog); **Mode B**: `MotionController` with blocking and `*Async` (`std::future<MotionResult>`) execution |
| **Guaranteed safe stop on exit and `Ctrl+C`** | RAII `~IRobot()` calls `stop()`; `Ros2Transport` intercepts `SIGINT`/`SIGTERM` before DDS teardown using `stop_dispatch_mutex_` + `watcher_cv_`, cancels active motion loops, and flushes zero commands 3× before `rclcpp::shutdown()` |
| **Physical myCobot 280 M5 & Gazebo arm parity** | `ArmModule` defaults to `ArmCommandMode::Service` (`listen_real_service`: `/set_coords`, `/get_coords`, `/set_angles`, `/get_angles`, `/set_gripper` via `ROBOT_SDK_HAS_MYCOBOT_INTERFACES`), also supports `ArmCommandMode::JointState` (legacy `slider_control_adaptive_gripper`) and `ArmCommandMode::PerJointScalar` (Gazebo `limo_ppe`), holding position on exit/`Ctrl+C` |
| **Automatic LIMO steering mode detection** | Optional `find_package(limo_msgs QUIET)` enables `subscribeLimoMotionMode` on `/limo_status` (`0=DiffDrive`, `1=Ackermann`, `2=Holonomic3D` Mecanum), paired with `MotionController::syncStrategyIfNeeded()` |
| **Testability without a live ROS 2 graph** | **Hexagonal Architecture** with `ITransport` port and in-memory `MockTransport` adapter for deterministic `CTest` unit tests |
| **Extensibility from outside the repository** | Inherit `IRobot` (or configure `GenericRobot`), inherit `SensorModule<T>`, register in `RobotFactory`, or use the optional `<robot_sdk/ros2_native.hpp>` escape hatch for custom ROS 2 message types |
| **Sensible defaults for physical hardware** | `LimoConfig::odom_topic` defaults to `"/wheel/odom"` and `arm_command_mode` defaults to `ArmCommandMode::Service` (physical `agx` `listen_real_service`); pass `--sim` in demos or set `odom_topic = "/odom"` + `ArmConfig::fromPrefix("/arm/joint")` for Gazebo `limo_ppe` |

### Why PIMPL + Hexagonal Architecture?

1. **ABI & Header Isolation (PIMPL):** External C++ projects often have their own build systems, C++17/20 flags, or dependency trees that clash with `ament_cmake` and `rclcpp` transitive headers. By hiding `rclcpp::Node`, executors, publishers, and subscribers behind a `struct Impl` pointer inside `librobot_sdk.so`, host code compiles with a single `#include <robot_sdk/robot_sdk.hpp>` and zero ROS 2 include directories.
2. **Clean Separation of Concerns (Hexagonal / Ports & Adapters):** Robots, sensor modules, and motion controllers depend only on the abstract `ITransport` interface—never on `rclcpp` directly. This keeps the codebase flat (4 layers), prevents ROS 2 types from bleeding into control algorithms, and enables fast unit testing with `MockTransport`.

---

## 2. System Architecture

`robot_sdk` is organized into **4 flat, unidirectional layers** following Hexagonal Architecture:

1. **Layer 1 — Pure C++17 Domain Types (`types.hpp`)**: Plain data structures (`Vec3`, `Quaternion`, `Pose3D`, `Twist`, `Odometry`, `LaserScan`, `ImuData`, `ImageData`, `JointState`, `ArmMoveMode`, `ArmCoords`, `ArmCoordLimits`, `MotionParams`, `MotionResult`, `KinematicsType`) with zero external dependencies.
2. **Layer 2 — Transport Layer (`transport.hpp`)**: The `ITransport` port (including `publishJointState` and `subscribeLimoMotionMode`) plus two adapters: `Ros2Transport` (PIMPL + Facade + RAII wrapping `rclcpp` and synchronized `SIGINT`/`SIGTERM` teardown) and `MockTransport` (in-memory test double).
3. **Layer 3 — Robot & Composable Module Layer (`robot.hpp`, `modules.hpp`, `robot_factory.hpp`)**: `IRobot` base class (`LimoRobot`, `BlueRov2Robot`, `GenericRobot`), `RobotFactory`, and composable `IModule` / `SensorModule<T>` attachments (`LidarModule`, `ImuModule`, `CameraModule`, `JointStateModule`, `ArmModule`).
4. **Layer 4 — Motion Control Layer (`motion_controller.hpp`)**: Closed-loop goal and waypoint execution (`MotionController` with `syncStrategyIfNeeded()` and `executeAckermannDistanceLoop()`) delegating kinematic velocity computation to interchangeable `IMotionStrategy` implementations (`DiffDriveStrategy`, `AckermannStrategy`, `Holonomic3DStrategy`).

![Architecture Overview](diagrams/architecture_overview.png)

```mermaid
flowchart TB
    subgraph Host["External / Professor C++ Application"]
        App["Host Code (#include robot_sdk/robot_sdk.hpp)"]
    end

    subgraph L4["Layer 4: Motion Control (Mode B)"]
        MC["MotionController (Blocking, Async & Dynamic Strategy Sync)"]
        Strat["IMotionStrategy (DiffDrive / Ackermann / Holonomic3D)"]
        MC --> Strat
    end

    subgraph L3["Layer 3: Robots & Composable Modules (Mode A)"]
        Factory["RobotFactory"]
        Robot["IRobot (LimoRobot / BlueRov2Robot / GenericRobot)"]
        Mods["IModule (Lidar / Imu / Camera / JointState / Arm)"]
        Factory -.-> Robot
        Robot *-- Mods
    end

    subgraph L2["Layer 2: Transport Port & Adapters"]
        ITrans["ITransport (Pure C++17 Interface)"]
        RosTrans["Ros2Transport (PIMPL + Facade + Safe SIGINT)"]
        MockTrans["MockTransport (Unit Testing)"]
        RosTrans -.->|implements| ITrans
        MockTrans -.->|implements| ITrans
    end

    subgraph L1["Layer 1: Domain Types"]
        Types["types.hpp (Pose3D, Twist, Odometry, LaserScan, ImuData, ImageData, JointState, MotionParams)"]
    end

    subgraph ROS["ROS 2 Runtime (Hidden inside librobot_sdk.so)"]
        Rclcpp["rclcpp::Node + SingleThreadedExecutor + DDS (+ optional limo_msgs)"]
        Native["Optional Escape Hatch: ros2_native.hpp"]
    end

    App --> MC
    App --> Robot
    App --> Factory
    MC --> Robot
    Robot --> ITrans
    Mods --> ITrans
    L4 -.-> Types
    L3 -.-> Types
    L2 -.-> Types
    RosTrans --> Rclcpp
    Native -.-> RosTrans
```

---

## 3. Design Patterns Used & Rationale

Every pattern in `robot_sdk` solves a concrete engineering requirement; no speculative abstractions are introduced.

| Pattern | Where Used | Rationale |
| :--- | :--- | :--- |
| **Hexagonal (Ports & Adapters)** | `ITransport` (port), `Ros2Transport` & `MockTransport` (adapters) | Decouples robot logic and motion control from ROS 2; enables unit tests without DDS or Gazebo. |
| **PIMPL** | `Ros2Transport::Impl` | Completely hides `rclcpp` and ROS 2 message headers (`std_msgs`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, optional `limo_msgs`) from public SDK headers and stabilizes ABI. |
| **Facade** | `Ros2Transport` | Wraps `rclcpp::init`, `Node`, `SingleThreadedExecutor`, publisher caching, and background spinning behind a minimal pure-C++ API. |
| **RAII** | `Ros2Transport`, `IRobot`, `SubscriptionHandle` | Guarantees deterministic cleanup: `~LimoRobot()` / `~BlueRov2Robot()` / `~GenericRobot()` unregisters and sends zero velocity/thrust; `~Ros2Transport()` coordinates `stop_dispatch_mutex_` + `watcher_cv_` and joins threads cleanly. |
| **Adapter** | `LimoRobot`, `BlueRov2Robot`, `GenericRobot` | Translates uniform domain commands (`Twist`, `stop()`) into robot-specific topics, Ackermann minimum-speed enforcement, and thruster mixing matrices. |
| **Composition over Inheritance** | `IRobot` holding `IModule` instances | Avoids a combinatorial explosion of robot subclasses (e.g., `LimoWithLidarAndArm`, `BlueRovWithSonarOnly`); modules are attached dynamically by `std::type_index`. |
| **Strategy** | `IMotionStrategy` (`DiffDrive`, `Ackermann`, `Holonomic3D`) | Separates goal-tracking loop management (`MotionController`) from robot-specific kinematics and allows runtime strategy switching when `/limo_status` reports a mode change. |
| **Factory** | `RobotFactory` | Centralizes robot creation (`createLimo`, `createBlueRov2`, `createGeneric`, `create`) and allows external code to register custom `IRobot` types via `registerRobot(...)`. |
| **Observer + Thread-Safe Snapshot** | `SensorModule<T>` (`latest()` + `onUpdate(cb)`) | Supports both polling (`latest()`) in synchronous loops and event-driven callbacks (`onUpdate`) without forcing mutexes onto user code. |
| **Escape Hatch** | `include/robot_sdk/ros2_native.hpp` | Allows advanced external users to access `rclcpp::Node::SharedPtr` via `getRos2Node()` for brand-new custom ROS 2 message types without polluting `<robot_sdk/robot_sdk.hpp>`. |

---

## 4. Class, Interface & Module Design

![Class Diagram](diagrams/class_diagram.png)

```mermaid
classDiagram
    class ITransport {
        <<interface>>
        +publishTwist(topic, Twist)
        +publishScalar(topic, double)
        +publishBool(topic, bool)
        +publishString(topic, string)
        +publishVector3(topic, Vec3)
        +publishJointState(topic, JointState)
        +subscribeOdometry(topic, cb) SubscriptionHandle
        +subscribeLaserScan(topic, cb) SubscriptionHandle
        +subscribeImu(topic, cb) SubscriptionHandle
        +subscribeImage(topic, cb) SubscriptionHandle
        +subscribeJointState(topic, cb) SubscriptionHandle
        +subscribeScalar(topic, cb) SubscriptionHandle
        +subscribeLimoMotionMode(topic, cb) SubscriptionHandle
        +registerRobot(cb) uint64_t
        +unregisterRobot(id)
        +isShutdownRequested() bool
        +requestStopAll()
    }

    class Ros2Transport {
        -unique_ptr~Impl~ impl_
        +Ros2Transport(opts)
        +~Ros2Transport()
        +requestStopAll()
    }

    class MockTransport {
        +injectOdometry(topic, Odometry)
        +injectLimoMotionMode(topic, KinematicsType)
        +lastTwist(topic) optional~Twist~
        +lastScalar(topic) optional~double~
        +lastJointState(topic) optional~JointState~
        +simulateShutdown()
    }

    ITransport <|.. Ros2Transport
    ITransport <|.. MockTransport

    class IModule {
        <<interface>>
        +name() string
        +attach(ITransport&)
        +detach()
    }

    class SensorModule~T~ {
        +latest() optional~T~
        +hasData() bool
        +onUpdate(callback)
    }

    class LidarModule
    class ImuModule
    class CameraModule
    class JointStateModule
    class ArmModule {
        +setCoords(coords, speed, mode) bool
        +getCoords() optional~ArmCoords~
        +setJointPositions(rad)
        +setJointPositionsDeg(deg)
        +setJointPositionDeg(idx, deg)
        +getJointPositionsDeg() optional~array~
        +goHome()
        +setGripper(rad)
        +openGripper()
        +closeGripper()
        +setCoordLimits(ArmCoordLimits)
        +setJointLimitsDeg(min, max)
        +setJointLimitDeg(idx, min, max)
        +getJointStates() optional~JointState~
    }

    IModule <|.. SensorModule
    SensorModule <|-- LidarModule
    SensorModule <|-- ImuModule
    SensorModule <|-- CameraModule
    SensorModule <|-- JointStateModule
    IModule <|.. ArmModule

    class IRobot {
        <<abstract>>
        #shared_ptr~ITransport~ transport_
        +setVelocity(Twist)
        +stop()
        +getOdometry() optional~Odometry~
        +getPose() optional~Pose3D~
        +kinematics() KinematicsType
        +addModule~M~(args...) M&
        +getModule~M~() M*
    }

    class LimoRobot {
        +setKinematics(KinematicsType)
        +hasDetectedKinematics() bool
    }

    class BlueRov2Robot {
        +setThrusters(array~double,6~)
        +setCameraTilt(double rad)
    }

    class GenericRobot

    IRobot <|-- LimoRobot
    IRobot <|-- BlueRov2Robot
    IRobot <|-- GenericRobot
    IRobot o-- ITransport
    IRobot *-- IModule

    class RobotFactory {
        +registerRobot(name, creator)
        +create(name, transport) unique_ptr~IRobot~
        +createLimo(transport, cfg) unique_ptr~LimoRobot~
        +createBlueRov2(transport, cfg) unique_ptr~BlueRov2Robot~
        +createGeneric(transport, cfg) unique_ptr~GenericRobot~
    }

    RobotFactory ..> IRobot

    class IMotionStrategy {
        <<interface>>
        +computeVelocity(current, goal, params) Twist
        +isGoalReached(current, goal, params) bool
    }

    class DiffDriveStrategy
    class AckermannStrategy
    class Holonomic3DStrategy

    IMotionStrategy <|.. DiffDriveStrategy
    IMotionStrategy <|.. AckermannStrategy
    IMotionStrategy <|.. Holonomic3DStrategy

    class MotionController {
        +moveDistance(meters, params) MotionResult
        +turnAngle(radians, params) MotionResult
        +goTo(Pose3D, params) MotionResult
        +followWaypoints(waypoints, params) MotionResult
        +moveDistanceAsync(meters, params) future~MotionResult~
        +goToAsync(Pose3D, params) future~MotionResult~
        +setStrategy(strategy)
        +cancel()
        +isBusy() bool
        -syncStrategyIfNeeded()
    }

    MotionController --> IRobot
    MotionController *-- IMotionStrategy
```

### 4.1 Umbrella Header (`include/robot_sdk/robot_sdk.hpp`)

External applications include a single header that aggregates the pure C++17 API (and explicitly **never** includes `ros2_native.hpp` or any ROS 2 header):

```cpp
#pragma once
#include <robot_sdk/types.hpp>
#include <robot_sdk/transport.hpp>
#include <robot_sdk/modules.hpp>
#include <robot_sdk/robot.hpp>
#include <robot_sdk/robot_factory.hpp>
#include <robot_sdk/motion_controller.hpp>
```

### 4.2 Domain Types (`include/robot_sdk/types.hpp`)

```cpp
#pragma once
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

namespace robot_sdk {

struct Vec3 {
    double x = 0.0, y = 0.0, z = 0.0;
    double norm() const;
};

struct Quaternion {
    double x = 0.0, y = 0.0, z = 0.0, w = 1.0;
    double roll() const;
    double pitch() const;
    double yaw() const;
    static Quaternion fromYaw(double yaw_rad);
};

struct Pose3D {
    Vec3 position;
    Quaternion orientation;
    double yaw() const;
    double distanceTo(const Pose3D& other) const;
    static Pose3D from2D(double x, double y, double yaw_rad = 0.0);
};

struct Twist {
    Vec3 linear;   // (vx, vy, vz) in m/s
    Vec3 angular;  // (wx, wy, wz) in rad/s
};

struct Odometry {
    double timestamp_sec = 0.0;
    std::string frame_id;
    std::string child_frame_id;
    Pose3D pose;
    Twist twist;
};

struct LaserScan {
    double timestamp_sec = 0.0;
    std::string frame_id;
    float angle_min = 0.0f, angle_max = 0.0f, angle_increment = 0.0f;
    float time_increment = 0.0f, scan_time = 0.0f;
    float range_min = 0.0f, range_max = 0.0f;
    std::vector<float> ranges;
    std::vector<float> intensities;
    float minRange() const;
};

struct ImuData {
    double timestamp_sec = 0.0;
    std::string frame_id;
    Quaternion orientation;
    Vec3 angular_velocity;
    Vec3 linear_acceleration;
};

struct ImageData {
    double timestamp_sec = 0.0;
    std::string frame_id;
    uint32_t width = 0, height = 0, step = 0;
    std::string encoding;                      // e.g. "rgb8", "16UC1", "bgr8"
    bool is_bigendian = false;
    std::vector<uint8_t> data;
};

struct JointState {
    double timestamp_sec = 0.0;
    std::vector<std::string> names;
    std::vector<double> positions;
    std::vector<double> velocities;
    std::vector<double> efforts;
};

enum class KinematicsType {
    DiffDrive,   // Differential drive / skid-steer (can rotate in place)
    Ackermann,   // Car-like steering (requires non-zero linear speed to turn)
    Holonomic3D  // Omnidirectional (BlueROV2 6-DOF & LIMO Mecanum mode)
};

enum class MotionResult {
    Succeeded,
    Cancelled,
    TimedOut,
    NoOdometry,
    InvalidGoal
};

struct MotionParams {
    double linear_speed = 0.25;               // m/s
    double angular_speed = 0.5;               // rad/s
    double position_tolerance = 0.05;         // m
    double yaw_tolerance = 0.05;              // rad
    double timeout_sec = 30.0;                // s (<= 0 disables timeout)
    double control_rate_hz = 20.0;            // Hz
    double min_ackermann_linear_speed = 0.20; // m/s when steering in Ackermann mode
    double kp_linear = 1.0;
    double kp_angular = 2.0;
    double kp_z = 1.0;
    bool match_final_yaw = true;
};

enum class ArmMoveMode { Angular = 0, Linear = 1 };

struct ArmCoords {
    double x = 0.0, y = 0.0, z = 0.0;     // mm in myCobot base frame
    double rx = 0.0, ry = 0.0, rz = 0.0;  // deg (intrinsic ZYX Euler)
};

struct ArmCoordLimits {
    double x_min = -280.0, x_max = 280.0;
    double y_min = -280.0, y_max = 280.0;
    double z_min = -15.0,  z_max = 415.0;
    double rx_min = -180.0, rx_max = 180.0;
    double ry_min = -180.0, ry_max = 180.0;
    double rz_min = -180.0, rz_max = 180.0;
    ArmCoords clamp(const ArmCoords& c) const;
    bool isWithin(const ArmCoords& c) const;
};

} // namespace robot_sdk
```

### 4.3 Transport Layer (`include/robot_sdk/transport.hpp`)

```cpp
#pragma once
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <robot_sdk/types.hpp>

namespace robot_sdk {

using SubscriptionId = uint64_t;

// RAII handle: unsubscribes automatically on destruction.
class SubscriptionHandle {
public:
    SubscriptionHandle() = default;
    SubscriptionHandle(SubscriptionId id, std::function<void()> unsubscribe);
    ~SubscriptionHandle();
    SubscriptionHandle(SubscriptionHandle&&) noexcept;
    SubscriptionHandle& operator=(SubscriptionHandle&&) noexcept;
    SubscriptionHandle(const SubscriptionHandle&) = delete;
    SubscriptionHandle& operator=(const SubscriptionHandle&) = delete;
    SubscriptionId id() const noexcept;
    explicit operator bool() const noexcept;
    void reset();
};

class ITransport {
public:
    virtual ~ITransport() = default;

    // Publishing
    virtual void publishTwist(const std::string& topic, const Twist& cmd) = 0;
    virtual void publishScalar(const std::string& topic, double value) = 0;
    virtual void publishBool(const std::string& topic, bool value) = 0;
    virtual void publishString(const std::string& topic, const std::string& value) = 0;
    virtual void publishVector3(const std::string& topic, const Vec3& value) = 0;
    virtual void publishJointState(const std::string& topic, const JointState& msg) {
        (void)topic; (void)msg; // Default no-op for external custom transports
    }

    // Subscribing
    virtual SubscriptionHandle subscribeOdometry(
        const std::string& topic, std::function<void(const Odometry&)> callback) = 0;
    virtual SubscriptionHandle subscribeLaserScan(
        const std::string& topic, std::function<void(const LaserScan&)> callback) = 0;
    virtual SubscriptionHandle subscribeImu(
        const std::string& topic, std::function<void(const ImuData&)> callback) = 0;
    virtual SubscriptionHandle subscribeImage(
        const std::string& topic, std::function<void(const ImageData&)> callback) = 0;
    virtual SubscriptionHandle subscribeJointState(
        const std::string& topic, std::function<void(const JointState&)> callback) = 0;
    virtual SubscriptionHandle subscribeScalar(
        const std::string& topic, std::function<void(double)> callback) = 0;
    virtual SubscriptionHandle subscribeLimoMotionMode(
        const std::string& topic, std::function<void(KinematicsType)> callback) {
        (void)topic; (void)callback;
        return {};
    }

    // Coordinated safe-stop hooks (invoked on SIGINT/SIGTERM before DDS teardown)
    virtual uint64_t registerRobot(std::function<void()> stop_callback) = 0;
    virtual void unregisterRobot(uint64_t registration_id) = 0;
    virtual bool isShutdownRequested() const = 0;
    virtual void requestStopAll() = 0;
};

struct Ros2TransportOptions {
    std::string node_name = "robot_sdk_node";
    std::string node_namespace = "";
    bool install_signal_handlers = true;  // Intercept SIGINT/SIGTERM for safe stop
    int stop_flush_ms = 50;               // Delay after publishing zero commands
};

class Ros2Transport : public ITransport {
public:
    explicit Ros2Transport(const Ros2TransportOptions& opts = {});
    explicit Ros2Transport(const std::string& node_name);
    ~Ros2Transport() override;
    Ros2Transport(const Ros2Transport&) = delete;
    Ros2Transport& operator=(const Ros2Transport&) = delete;

    void publishTwist(const std::string& topic, const Twist& cmd) override;
    void publishScalar(const std::string& topic, double value) override;
    void publishBool(const std::string& topic, bool value) override;
    void publishString(const std::string& topic, const std::string& value) override;
    void publishVector3(const std::string& topic, const Vec3& value) override;
    void publishJointState(const std::string& topic, const JointState& msg) override;

    SubscriptionHandle subscribeOdometry(const std::string&, std::function<void(const Odometry&)>) override;
    SubscriptionHandle subscribeLaserScan(const std::string&, std::function<void(const LaserScan&)>) override;
    SubscriptionHandle subscribeImu(const std::string&, std::function<void(const ImuData&)>) override;
    SubscriptionHandle subscribeImage(const std::string&, std::function<void(const ImageData&)>) override;
    SubscriptionHandle subscribeJointState(const std::string&, std::function<void(const JointState&)>) override;
    SubscriptionHandle subscribeScalar(const std::string&, std::function<void(double)>) override;
    SubscriptionHandle subscribeLimoMotionMode(const std::string&, std::function<void(KinematicsType)>) override;

    uint64_t registerRobot(std::function<void()> stop_callback) override;
    void unregisterRobot(uint64_t registration_id) override;
    bool isShutdownRequested() const override;
    void requestStopAll() override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    friend struct detail::Ros2NativeAccessor; // Used solely by ros2_native.hpp
};

// In-memory adapter for unit testing robots, modules, and MotionController without ROS 2.
class MockTransport : public ITransport {
public:
    // ... ITransport overrides (including publishJointState & subscribeLimoMotionMode) ...
    void injectOdometry(const std::string& topic, const Odometry& msg);
    void injectLaserScan(const std::string& topic, const LaserScan& msg);
    void injectJointState(const std::string& topic, const JointState& msg);
    void injectLimoMotionMode(const std::string& topic, KinematicsType mode);
    void simulateShutdown();
    std::optional<Twist> lastTwist(const std::string& topic) const;
    std::optional<double> lastScalar(const std::string& topic) const;
    std::optional<JointState> lastJointState(const std::string& topic) const;
    std::vector<JointState> jointStateHistory(const std::string& topic) const;
};

} // namespace robot_sdk
```

#### Transport Additions for Physical Hardware

* **`publishJointState` (`ITransport`, `Ros2Transport`, `MockTransport`)**: Publishes `sensor_msgs/msg/JointState` stamped with `node_->now()` via a lazily cached `joint_state_pubs_` map in `Ros2Transport::Impl` and records chronological `joint_state_history_` in `MockTransport`.
* **Optional `limo_msgs` & `mycobot_interfaces` Auto-Detection (`ROBOT_SDK_HAS_LIMO_MSGS`, `ROBOT_SDK_HAS_MYCOBOT_INTERFACES`)**: `CMakeLists.txt` runs `find_package(limo_msgs QUIET)` and `find_package(mycobot_interfaces QUIET)`. When `~/limo_ros2_ws/install/setup.bash` is sourced on `agx`, both are linked `PRIVATE` with `ROBOT_SDK_HAS_LIMO_MSGS=1` and `ROBOT_SDK_HAS_MYCOBOT_INTERFACES=1` (enabling `SetCoords`, `GetCoords`, `SetAngles`, `GetAngles`, and `GripperStatus` service clients in `Ros2Transport`); otherwise they compile cleanly as `0` on simulation PCs without those packages.
* **`subscribeLimoMotionMode` on `/limo_status`**: When `ROBOT_SDK_HAS_LIMO_MSGS == 1`, `Ros2Transport` subscribes to `limo_msgs/msg/LimoStatus` and maps `msg->motion_mode`:
  * `0` $\rightarrow$ `KinematicsType::DiffDrive` (`MODE_FOUR_DIFF`)
  * `1` $\rightarrow$ `KinematicsType::Ackermann` (`MODE_ACKERMANN`)
  * `2` $\rightarrow$ `KinematicsType::Holonomic3D` (`MODE_MCNAMU`, omnidirectional Mecanum)

### 4.4 Composable Modules (`include/robot_sdk/modules.hpp`)

```cpp
#pragma once
#include <array>
#include <cstddef>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <robot_sdk/transport.hpp>
#include <robot_sdk/types.hpp>

namespace robot_sdk {

class IModule {
public:
    virtual ~IModule() = default;
    virtual std::string name() const = 0;
    virtual void attach(ITransport& transport) = 0;
    virtual void detach() = 0;
};

template <typename T>
class SensorModule : public IModule {
public:
    explicit SensorModule(std::string topic) : topic_(std::move(topic)) {}

    std::optional<T> latest() const;
    bool hasData() const;
    void onUpdate(std::function<void(const T&)> callback);
    const std::string& topic() const { return topic_; }
    void detach() override { sub_.reset(); }

protected:
    void update(const T& sample); // Updates latest_ under mutex, invokes callback outside lock

    std::string topic_;
    SubscriptionHandle sub_;
    mutable std::mutex mutex_;
    std::optional<T> latest_;
    std::function<void(const T&)> user_callback_;
};

class LidarModule : public SensorModule<LaserScan> { /* default topic: "/scan" */ };
class ImuModule   : public SensorModule<ImuData>   { /* default topic: "/imu" */ };
class CameraModule : public SensorModule<ImageData> { /* default topic: "/camera/color/image_raw" */ };
class JointStateModule : public SensorModule<JointState> { /* default topic: "/joint_states" */ };

enum class ArmCommandMode {
    Service,        // Physical myCobot 280 M5 (listen_real_service): /set_coords, /get_coords, /set_angles, /get_angles, /set_gripper
    JointState,     // Physical myCobot 280 M5 (slider_control_adaptive_gripper): 7-element JointState on joint_cmd_topic
    PerJointScalar  // Gazebo limo_ppe: individual std_msgs/Float64 per joint & gripper
};

struct ArmConfig {
    ArmCommandMode command_mode = ArmCommandMode::Service;
    std::string set_coords_service = "/set_coords";
    std::string get_coords_service = "/get_coords";
    std::string set_angles_service = "/set_angles";
    std::string get_angles_service = "/get_angles";
    std::string set_gripper_service = "/set_gripper";
    int default_speed = 30;
    ArmMoveMode default_move_mode = ArmMoveMode::Linear;
    double service_timeout_sec = 2.0;
    ArmCoordLimits coord_limits;
    std::string joint_cmd_topic = "/joint_states";
    std::array<std::string, 7> joint_names = {
        "joint2_to_joint1", "joint3_to_joint2", "joint4_to_joint3",
        "joint5_to_joint4", "joint6_to_joint5", "joint6output_to_joint6",
        "gripper_controller"
    };
    std::array<std::string, 6> joint_cmd_topics = {
        "/arm/joint1/cmd_pos", "/arm/joint2/cmd_pos", "/arm/joint3/cmd_pos",
        "/arm/joint4/cmd_pos", "/arm/joint5/cmd_pos", "/arm/joint6/cmd_pos"
    };
    std::string gripper_cmd_topic = "/arm/gripper/cmd_pos";
    std::string joint_states_topic = "/joint_states";
    double gripper_min = -0.74; // rad
    double gripper_max =  0.15; // rad
    double initial_gripper_rad = 0.0;

    // myCobot 280 M5 physical defaults: +-165 deg (J1-J5), +-175 deg (J6)
    std::array<double, 6> joint_min_rad = {
        -2.8797932658, -2.8797932658, -2.8797932658,
        -2.8797932658, -2.8797932658, -3.0543261910
    };
    std::array<double, 6> joint_max_rad = {
        2.8797932658, 2.8797932658, 2.8797932658,
        2.8797932658, 2.8797932658, 3.0543261910
    };

    void setJointLimitsDeg(const std::array<double, 6>& min_deg,
                           const std::array<double, 6>& max_deg);
    void setJointLimitDeg(std::size_t joint_index, double min_deg, double max_deg);

    static ArmConfig fromPrefix(
        const std::string& joint_prefix,
        const std::string& gripper_topic = "/arm/gripper/cmd_pos",
        const std::string& joint_states_topic = "/joint_states");
};

class ArmModule : public IModule {
public:
    explicit ArmModule(ArmConfig config = {});
    ~ArmModule() override = default; // Holds current position on exit (no command sent)

    std::string name() const override { return "arm"; }
    void attach(ITransport& transport) override;
    void detach() override;

    void setJointPositions(const std::array<double, 6>& positions_rad);
    void setJointPosition(std::size_t joint_index, double position_rad);
    void setJointPositionsDeg(const std::array<double, 6>& positions_deg);
    void setJointPositionDeg(std::size_t joint_index, double position_deg);
    void goHome();

    void setGripper(double position_rad);
    void openGripper();
    void closeGripper();

    void setJointLimits(const std::array<double, 6>& min_rad,
                        const std::array<double, 6>& max_rad);
    void setJointLimitsDeg(const std::array<double, 6>& min_deg,
                           const std::array<double, 6>& max_deg);
    void setJointLimitDeg(std::size_t joint_index, double min_deg, double max_deg);

    bool setCoords(const ArmCoords& coords, int speed = -1,
                   std::optional<ArmMoveMode> mode = std::nullopt);
    std::optional<ArmCoords> getCoords() const;
    std::optional<std::array<double, 6>> getJointPositionsDeg() const;
    void setCoordLimits(const ArmCoordLimits& limits);
    ArmCoordLimits coordLimits() const;
    ArmCommandMode commandMode() const;

    std::array<double, 6> targetJointPositions() const;
    std::array<double, 6> targetJointPositionsDeg() const;
    double targetGripperPosition() const;
    std::optional<JointState> getJointStates() const;
    const ArmConfig& config() const;
};

} // namespace robot_sdk
```

#### Physical myCobot 280 M5 Arm Design Notes

* **Three Command Modes (`ArmCommandMode::Service`, `JointState`, `PerJointScalar`):**
  * **`ArmCommandMode::Service` (default):** Calls ROS 2 services (`/set_coords`, `/get_coords`, `/set_angles`, `/get_angles`, `/set_gripper`) exposed by `mycobot_280 listen_real_service` (`limo_all.launch.py` with `arm_mode:=service`, default) via `ROBOT_SDK_HAS_MYCOBOT_INTERFACES`. Enables Cartesian end-effector control (`setCoords`/`getCoords`) clamped by `ArmCoordLimits`, plus live joint feedback (`getJointPositionsDeg`).
  * **`ArmCommandMode::JointState` (legacy `--slider`):** Publishes a complete 7-element `JointState` (`[j1..j6, gripper]`) with names `["joint2_to_joint1", "joint3_to_joint2", "joint4_to_joint3", "joint5_to_joint4", "joint6_to_joint5", "joint6output_to_joint6", "gripper_controller"]` on `/joint_states`, matching `mycobot_280 slider_control_adaptive_gripper` (`arm_mode:=slider`).
  * **`ArmCommandMode::PerJointScalar` (Gazebo `--sim`):** Configured via `ArmConfig::fromPrefix("/arm/joint")` (or `LimoConfig::arm_command_mode = ArmCommandMode::PerJointScalar`), publishing individual `std_msgs/msg/Float64` commands to `/arm/joint1..6/cmd_pos` and `/arm/gripper/cmd_pos`.
* **Stateful Target Tracking & Workspace Limits:** `ArmModule` tracks both `target_joints_rad_` and `target_gripper_rad_` under `mutex_`, clamps Cartesian targets to `ArmCoordLimits` (`x/y in [-280, 280] mm`, `z in [-15, 415] mm`, `rx/ry/rz in [-180, 180] deg`), and clamps joint targets to myCobot 280 M5 physical limits ($\pm 165^\circ$ for J1–J5, $\pm 175^\circ$ for J6, tighten via `setJointLimitDeg()`). Neither `detach()` nor `~ArmModule()` publishes any motion command, so the arm **holds its current position on normal exit and `Ctrl+C`**.

### 4.5 Robot Layer (`include/robot_sdk/robot.hpp`)

```cpp
#pragma once
#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <typeindex>
#include <unordered_map>
#include <robot_sdk/modules.hpp>
#include <robot_sdk/transport.hpp>
#include <robot_sdk/types.hpp>

namespace robot_sdk {

class IRobot {
public:
    explicit IRobot(std::shared_ptr<ITransport> transport);
    virtual ~IRobot(); // Unregisters stop callback and detaches modules

    IRobot(const IRobot&) = delete;
    IRobot& operator=(const IRobot&) = delete;

    virtual std::string name() const = 0;
    virtual KinematicsType kinematics() const = 0;

    // Mode A: Direct velocity command (safety-clamped, no watchdog)
    virtual void setVelocity(const Twist& cmd) = 0;
    virtual void stop() = 0;

    virtual std::optional<Odometry> getOdometry() const;
    std::optional<Pose3D> getPose() const;

    template <typename T, typename... Args>
    T& addModule(Args&&... args);

    template <typename T>
    T* getModule() const;

    LidarModule* lidar() const;
    ImuModule* imu() const;
    CameraModule* camera() const;
    ArmModule* arm() const;
    JointStateModule* jointStates() const;

    ITransport& transport();
    const ITransport& transport() const;
};

struct LimoConfig {
    std::string odom_topic = "/wheel/odom"; // Physical LIMO default; use "/odom" for Gazebo limo_ppe
    std::string cmd_vel_topic = "/cmd_vel";
    std::string scan_topic = "/scan";
    std::string imu_topic = "/imu";
    std::string camera_topic = "";
    bool enable_arm = false;
    ArmCommandMode arm_command_mode = ArmCommandMode::Service;
    std::string arm_joint_cmd_topic = "/joint_states";
    std::string arm_joint_prefix = "/arm/joint";
    std::string arm_gripper_topic = "/arm/gripper/cmd_pos";
    std::string joint_states_topic = "/joint_states";
    std::string status_topic = "/limo_status";
    bool auto_detect_kinematics = true;
    KinematicsType kinematics = KinematicsType::DiffDrive;
    double max_linear_speed = 0.5;            // m/s
    double max_angular_speed = 1.0;           // rad/s
    double min_ackermann_linear_speed = 0.20; // m/s
};

class LimoRobot : public IRobot {
public:
    LimoRobot(std::shared_ptr<ITransport> transport, LimoConfig config = {});
    ~LimoRobot() override;

    std::string name() const override { return "limo"; }
    KinematicsType kinematics() const override;
    void setVelocity(const Twist& cmd) override;
    void stop() override;

    const LimoConfig& config() const;
    void setKinematics(KinematicsType mode);
    bool hasDetectedKinematics() const;
};

struct BlueRov2Config {
    std::string odom_topic = "/bluerov2/odom";
    std::string thruster_prefix = "/bluerov2/cmd_thruster";
    std::string tilt_topic = "/bluerov2/cmd_tilt";
    std::string sonar_topic = "/bluerov2/sonar";
    std::string imu_topic = "/bluerov2/imu";
    std::string image_topic = "/bluerov2/image";
    std::string joint_states_topic = "/bluerov2/joint_states";
    double max_thrust_n = 20.0;
    double max_linear_speed = 1.0;
    double max_angular_speed = 1.0;
    double surge_gain_n = 15.0;
    double sway_gain_n  = 15.0;
    double heave_gain_n = 15.0;
    double yaw_gain_n   = 10.0;
    double tilt_min_rad = -1.0471975512; // -pi/3
    double tilt_max_rad =  1.0471975512; // +pi/3
};

class BlueRov2Robot : public IRobot {
public:
    BlueRov2Robot(std::shared_ptr<ITransport> transport, BlueRov2Config config = {});
    ~BlueRov2Robot() override;

    std::string name() const override { return "bluerov2"; }
    KinematicsType kinematics() const override { return KinematicsType::Holonomic3D; }
    void setVelocity(const Twist& cmd) override;
    void stop() override;
    void setThrusters(const std::array<double, 6>& thrusts_n);
    void setCameraTilt(double radians);
    const BlueRov2Config& config() const;
};

struct GenericRobotConfig {
    std::string name = "generic_robot";
    std::string cmd_vel_topic = "/cmd_vel";
    std::string odom_topic = "/odom";
    std::string scan_topic = "";
    std::string imu_topic = "";
    std::string camera_topic = "";
    KinematicsType kinematics = KinematicsType::DiffDrive;
    double max_linear_speed = 1.0;
    double max_angular_speed = 1.5;
};

class GenericRobot : public IRobot {
public:
    GenericRobot(std::shared_ptr<ITransport> transport, GenericRobotConfig config = {});
    ~GenericRobot() override;

    std::string name() const override { return config_.name; }
    KinematicsType kinematics() const override { return config_.kinematics; }
    void setVelocity(const Twist& cmd) override;
    void stop() override;
    const GenericRobotConfig& config() const;
};

} // namespace robot_sdk
```

### 4.6 Robot Factory (`include/robot_sdk/robot_factory.hpp`)

```cpp
#pragma once
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include <robot_sdk/robot.hpp>

namespace robot_sdk {

class RobotFactory {
public:
    using Creator = std::function<std::unique_ptr<IRobot>(std::shared_ptr<ITransport>)>;

    static RobotFactory& instance();
    static std::unique_ptr<LimoRobot> createLimo(
        std::shared_ptr<ITransport> transport, const LimoConfig& config = {});
    static std::unique_ptr<BlueRov2Robot> createBlueRov2(
        std::shared_ptr<ITransport> transport, const BlueRov2Config& config = {});
    static std::unique_ptr<GenericRobot> createGeneric(
        std::shared_ptr<ITransport> transport, const GenericRobotConfig& config = {});

    void registerRobot(const std::string& type_name, Creator creator);
    std::unique_ptr<IRobot> create(
        const std::string& type_name, std::shared_ptr<ITransport> transport) const;
    std::vector<std::string> registeredTypes() const;
};

} // namespace robot_sdk
```

Built-in presets registered automatically in `RobotFactory::instance()`: `"limo"` (physical `/wheel/odom`), `"limo_sim"` (Gazebo `/odom`), `"bluerov2"`, and `"generic"`.

### 4.7 Motion Control Layer (`include/robot_sdk/motion_controller.hpp`)

```cpp
#pragma once
#include <atomic>
#include <future>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>
#include <robot_sdk/robot.hpp>
#include <robot_sdk/types.hpp>

namespace robot_sdk {

class IMotionStrategy {
public:
    virtual ~IMotionStrategy() = default;
    virtual std::string name() const = 0;
    virtual Twist computeVelocity(
        const Pose3D& current, const Pose3D& goal, const MotionParams& params) = 0;
    virtual bool isGoalReached(
        const Pose3D& current, const Pose3D& goal, const MotionParams& params) const = 0;
    virtual void reset() {}
};

class DiffDriveStrategy   : public IMotionStrategy { /* ... */ };
class AckermannStrategy   : public IMotionStrategy { /* ... */ };
class Holonomic3DStrategy : public IMotionStrategy { /* ... */ };

class MotionController {
public:
    // Automatically picks DiffDrive / Ackermann / Holonomic3D from robot.kinematics()
    explicit MotionController(IRobot& robot);
    MotionController(IRobot& robot, std::unique_ptr<IMotionStrategy> strategy);
    ~MotionController(); // Unregisters stop callback, cancels active motion, joins worker thread

    static std::unique_ptr<IMotionStrategy> createStrategy(KinematicsType kinematics);

    // Blocking Mode B API
    MotionResult moveDistance(double distance_m, const MotionParams& params = {});
    MotionResult turnAngle(double angle_rad, const MotionParams& params = {});
    MotionResult goTo(const Pose3D& goal, const MotionParams& params = {});
    MotionResult followWaypoints(const std::vector<Pose3D>& waypoints,
                                 const MotionParams& params = {});

    // Non-blocking Mode B API
    std::future<MotionResult> moveDistanceAsync(double distance_m,
                                                const MotionParams& params = {});
    std::future<MotionResult> turnAngleAsync(double angle_rad,
                                             const MotionParams& params = {});
    std::future<MotionResult> goToAsync(const Pose3D& goal,
                                        const MotionParams& params = {});
    std::future<MotionResult> followWaypointsAsync(const std::vector<Pose3D>& waypoints,
                                                   const MotionParams& params = {});

    void cancel();
    bool isBusy() const;
    void setStrategy(std::unique_ptr<IMotionStrategy> strategy);
    const IMotionStrategy& strategy() const;

private:
    void syncStrategyIfNeeded(); // Rebuilds strategy_ if auto_strategy_ && robot_.kinematics() changed

    IRobot& robot_;
    std::unique_ptr<IMotionStrategy> strategy_;
    bool auto_strategy_ = false;
    KinematicsType active_kinematics_ = KinematicsType::DiffDrive;
    uint64_t stop_registration_id_ = 0;
    std::atomic<bool> cancel_requested_{false};
    std::atomic<bool> busy_{false};
    mutable std::mutex task_mutex_;
    std::thread worker_thread_;
};

} // namespace robot_sdk
```

### 4.8 Optional Escape Hatch (`include/robot_sdk/ros2_native.hpp`)

Never included by `robot_sdk.hpp`. Only for external projects that already depend on ROS 2 and want to publish/subscribe a custom ROS 2 message type on the SDK's existing `rclcpp::Node`:

```cpp
#pragma once
#include <rclcpp/node.hpp>
#include <robot_sdk/transport.hpp>

namespace robot_sdk {

// Returns the underlying rclcpp::Node owned by Ros2Transport.
// Keeps all subscriptions spinning on the SDK's SingleThreadedExecutor.
rclcpp::Node::SharedPtr getRos2Node(Ros2Transport& transport);

} // namespace robot_sdk
```

---

## 5. Control Modes, Threading & Safe Shutdown (`Ctrl+C`)

![Control and Shutdown Sequence](diagrams/sequence_control_shutdown.png)

```mermaid
sequenceDiagram
    participant User as External C++ App
    participant MC as MotionController
    participant Robot as IRobot (Limo / BlueROV2)
    participant Trans as Ros2Transport (PIMPL)
    participant Sig as Signal Watcher Thread
    participant ROS as rclcpp / DDS

    Note over User,ROS: Mode A: Direct Velocity
    User->>Robot: setVelocity(Twist)
    Robot->>Robot: Safety clamp / Ackermann min speed / thruster mixing
    Robot->>Trans: publishTwist / publishScalar
    Trans->>ROS: pub->publish(msg)

    Note over User,ROS: Mode B: Closed-Loop Goal (Blocking or Async)
    User->>MC: goTo(target) or goToAsync(target)
    loop at 20 Hz until reached or cancelled
        ROS-->>Trans: Odometry callback (Executor Thread)
        Trans-->>Robot: Update latest_odom_ snapshot
        MC->>Robot: getOdometry()
        MC->>MC: syncStrategyIfNeeded() + strategy->computeVelocity(...)
        MC->>Robot: setVelocity(cmd)
        Robot->>Trans: publishTwist / publishScalar
        Trans->>ROS: pub->publish(msg)
    end
    MC->>Robot: stop()
    MC-->>User: MotionResult::Succeeded

    Note over User,ROS: Guaranteed Safe Shutdown on Ctrl+C (SIGINT / SIGTERM)
    Sig->>Trans: POSIX sigaction sets g_signal_received
    Trans->>Trans: requestStopAll() -> shutdown_requested_ = true
    Trans->>MC: stop_callback() -> cancel()
    MC-->>User: MotionResult::Cancelled
    Trans->>Robot: stop_callback() -> stop()
    Robot->>Trans: publish zero Twist / zero Thrusters (3x across stop_flush_ms)
    Trans->>ROS: pub->publish(zero_msg) while DDS is still live
    Trans->>Trans: watcher_cv_.wait_for(...)
    Trans->>ROS: executor_->cancel(), rclcpp::shutdown()
```

### 5.1 Control Modes

* **Mode A — Direct Velocity (`robot->setVelocity(cmd)`)**:
  * Publishes immediately to the transport after applying robot-specific safety clamps (e.g., `max_linear_speed`, `max_angular_speed`, `min_ackermann_linear_speed` when steering in Ackermann mode, or `max_thrust_n`).
  * **No internal watchdog timer**: `robot_sdk` does not artificially zero out commands on a timer. If your application holds a velocity on the physical LIMO (`limo_base`), remember that the *hardware driver* has its own watchdog and expects `/cmd_vel` at ~10 Hz (just like `teleop_demo`).
* **Mode B — Closed-Loop Goals & Sequences (`MotionController`)**:
  * Runs a deterministic closed-loop controller (default `20.0 Hz` via `MotionParams::control_rate_hz`) reading `robot.getOdometry()` and commanding `robot.setVelocity(...)`.
  * Supports sequential navigation such as `"move 2m forward, then turn 90° right, then move 1m"` via chained blocking calls (`moveDistance`, `turnAngle`, `goTo`) or `followWaypoints(...)`.
  * **Dynamic Strategy Sync (`syncStrategyIfNeeded`)**: When constructed with `MotionController(robot)`, `auto_strategy_` is enabled. Before and during each control tick, `syncStrategyIfNeeded()` checks `robot_.kinematics()` and swaps the active `IMotionStrategy` automatically if `/limo_status` updates `LimoRobot`'s kinematic mode (e.g., physical latch switched between `DiffDrive` and `Ackermann`).
  * **Ackermann Longitudinal Loop (`executeAckermannDistanceLoop`)**: During `moveDistance()` in `KinematicsType::Ackermann`, standard Euclidean distance-to-point tracking can orbit sideways if lateral drift accumulates (`atan2(dy_body, dx_body)` flips near the end). `executeAckermannDistanceLoop` projects displacement along the start heading (`progress = dir * (dx * ux + dy * uy)`), steers gently to hold `start_yaw`, and enforces `min_ackermann_linear_speed` (`0.20 m/s`).
  * **Blocking by default**: Calls return a `MotionResult` (`Succeeded`, `Cancelled`, `TimedOut`, `NoOdometry`, `InvalidGoal`) and always call `robot.stop()` before returning.
  * **Non-blocking (`*Async`)**: Launches the same control loop on a managed worker thread (`worker_thread_`) and returns `std::future<MotionResult>`. Call `cancel()` at any time to abort safely and stop the robot, or `isBusy()` to check status.

### 5.2 Kinematic Strategies

| Strategy | Used By | Behavior |
| :--- | :--- | :--- |
| **`DiffDriveStrategy`** | LIMO (`MODE_FOUR_DIFF` / `0`), `limo_ppe`, `GenericRobot` | Rotate-in-place toward bearing when heading error exceeds `0.5 rad` (~28.6°), then proportional linear + angular drive to target, then optional final yaw alignment (`match_final_yaw`). Reverse `moveDistance` uses `executeReverseDiffDriveDistanceLoop`. |
| **`AckermannStrategy`** | LIMO (`MODE_ACKERMANN` / `1`) | Enforces non-holonomic constraint (`linear.x != 0` with `|vx| >= min_ackermann_linear_speed = 0.20 m/s` whenever `|angular.z| > 1e-4`). Supports forward steering and reversing arcs (`dx_body < -0.05`); straight `moveDistance` uses `executeAckermannDistanceLoop`. |
| **`Holonomic3DStrategy`** | BlueROV2, LIMO (`MODE_MCNAMU` / `2`) | Transforms 3D position error into the vehicle body frame and computes proportional surge (`vx`), strafe (`vy`), heave (`vz`), and yaw rate (`wz`), normalizing `(vx, vy)` to preserve planar heading. |

### 5.3 Thread-Safety Model

1. **Executor Thread** (`Ros2Transport`): Runs `rclcpp::executors::SingleThreadedExecutor::spin()` to process incoming ROS 2 subscriptions.
2. **Snapshot Locks**: Every `SensorModule<T>`, `ArmModule`, and `IRobot::latest_odom_` guards its state with a short-lived `std::mutex`. `SensorModule<T>::update()` copies `user_callback_` under the lock and invokes it *outside* the lock to prevent deadlocks if a callback calls `setVelocity()`.
3. **Motion Exclusivity**: `MotionController` uses `task_mutex_`, `cancel_requested_`, and `std::atomic<bool> busy_` so only one closed-loop task runs on a given robot at a time; starting a new task cancels and joins any previous `worker_thread_` cleanly.
4. **Publisher & Subscription Stores**: `Ros2Transport::Impl` protects lazy publisher caches (`twist_pubs_`, `scalar_pubs_`, `bool_pubs_`, `string_pubs_`, `vector3_pubs_`, `joint_state_pubs_`) with `pub_mutex_` and tracks subscriptions in a `std::shared_ptr<SubscriptionStore>` so `SubscriptionHandle::reset()` remains safe even if a handle outlives `Ros2Transport`.

### 5.4 Guaranteed Safe Stop on Exit & `Ctrl+C` (Foxy vs. Jazzy)

By default, `rclcpp::init()` installs its own `SIGINT` handler that immediately tears down the ROS 2 context and DDS middleware. If that happens, any `stop()` call inside a destructor or signal handler fails silently because DDS can no longer transmit the zero command—leaving a robot moving!

`Ros2Transport` prevents this using a **4-step synchronized safe-stop sequence**:

1. **Disable `rclcpp`'s built-in signal handler** during `rclcpp::init` via SFINAE (`disableRclcppSignalShutdown` in `src/transport/ros2_transport.cpp`):
   * **ROS 2 Jazzy**: Detects `opts.shutdown_on_signal` (`HasShutdownOnSignal`) and sets it to `false`.
   * **ROS 2 Foxy**: Detects `opts.shutdown_on_sigint` (`HasShutdownOnSigint`) and sets it to `false`.
2. **Install a POSIX `sigaction` signal handler** (`robotSdkPosixSignalHandler` setting `volatile std::sig_atomic_t g_signal_received`, ref-counted by `g_sigaction_refcount`) monitored by `signal_thread_` (`watchSignals()`, woken immediately on teardown via `watcher_mutex_` + `watcher_cv_`).
3. **Synchronized stop dispatch while DDS is still live (`invokeStopCallbacksWithFlush`)**:
   * Set `shutdown_requested_ = true`.
   * Acquire `stop_dispatch_mutex_` + `robots_mutex_` and invoke registered callbacks in ascending registration ID order (`MotionController::cancel()` and `IRobot::stop()`).
   * Holding `stop_dispatch_mutex_` inside both `unregisterRobot()` and `invokeStopCallbacksWithFlush()` prevents use-after-free races on ROS 2 Foxy if a robot destructor runs concurrently with `SIGINT` teardown.
   * Repeat zero commands **3 times** (`kStopRepeats = 3`) across `stop_flush_ms` (default `50 ms`, interruptible via `watcher_cv_.wait_for`) to mitigate UDP packet loss before DDS closes.
   * Note: `ArmModule` is **not** zeroed or moved on stop—it intentionally holds its last commanded pose on exit and `Ctrl+C`.
4. **Tear down ROS 2 cleanly**: Wake and join `signal_thread_`, cancel `SingleThreadedExecutor`, join `spin_thread_`, invalidate `sub_store_`, clear publisher caches, remove node, restore previous signal handlers, and call `rclcpp::shutdown()`.

If the program exits normally (without `Ctrl+C`), RAII guarantees the same safety: `~MotionController()` unregisters, cancels, and joins `worker_thread_`, derived robot destructors (`~LimoRobot()`, `~BlueRov2Robot()`, `~GenericRobot()`) unregister and call `stop()`, and `~Ros2Transport()` runs `shutdown()`.

---

## 6. Robot Configurations & ROS 2 Topic Mapping

### 6.1 AgileX LIMO + myCobot 280 M5 — Simulation vs. Real Robot Comparison

| Aspect | Physical LIMO (`agx`, ROS 2 Foxy — **SDK Default**) | Gazebo LIMO (`limo_ppe`, ROS 2 Jazzy — **`--sim`**) | ROS 2 Message Type | SDK Component |
| :--- | :--- | :--- | :--- | :--- |
| **ROS 2 Distro & OS** | ROS 2 Foxy (Ubuntu 20.04 on Jetson Nano `agx`) | ROS 2 Jazzy (Ubuntu 24.04 + Gazebo Harmonic) | — | CMake `robot_sdk_link_ros2_pkg` |
| **Launch Stack** | `ros2 launch limo_base limo_all.launch.py` (`use_mcnamu`, `camera`, `arm`, `arm_mode:=service\|slider`, `port:=/dev/ttyACM0`, `baud:=115200`, `unity:=false`, `unity_port:=5000`) | `ros2 launch limo_ppe sim.launch.py` | — | External bringup |
| **Base Velocity** | `/cmd_vel` (~10 Hz driver watchdog) | `/cmd_vel` | `geometry_msgs/msg/Twist` | `LimoRobot::setVelocity` |
| **Odometry Topic** | **`/wheel/odom`** *(SDK default)* | **`/odom`** *(via `--sim` or `LimoConfig::odom_topic`)* | `nav_msgs/msg/Odometry` | `LimoRobot::getOdometry` |
| **Steering Auto-Detect** | `/limo_status` (`ROBOT_SDK_HAS_LIMO_MSGS=1` maps `0/1/2` automatically) | *(no `/limo_status`; uses `KinematicsType::DiffDrive`)* | `limo_msgs/msg/LimoStatus` | `Ros2Transport::subscribeLimoMotionMode` |
| **2D LiDAR** | `/scan` (YDLIDAR T-mini Pro, `-110°..+110°`) | `/scan` (360° GPU LiDAR, 10 Hz) | `sensor_msgs/msg/LaserScan` | `LidarModule` |
| **IMU** | `/imu` | *(not present in `limo_ppe`)* | `sensor_msgs/msg/Imu` | `ImuModule` |
| **RGB / Depth Camera** | `/camera/color/image_raw` (`rgb8`), `/camera/depth/image_raw` (`16UC1`) | *(not present in `limo_ppe`)* | `sensor_msgs/msg/Image` | `CameraModule` |
| **Joint States Feedback** | `/joint_states` (`mycobot_280` + `pymycobot 4.0.4`) | `/joint_states` (4 wheels + 6 arm + 6 gripper) | `sensor_msgs/msg/JointState` | `ArmModule` / `JointStateModule` |
| **Arm Command Mode** | **`ArmCommandMode::Service`** *(SDK default)* — `listen_real_service` (`arm_mode:=service`): `/set_coords`, `/get_coords`, `/set_angles`, `/get_angles`, `/set_gripper`; legacy `ArmCommandMode::JointState` (`arm_mode:=slider`, `slider_control_adaptive_gripper`) | **`ArmCommandMode::PerJointScalar`** *(via `--sim` or `ArmConfig::fromPrefix("/arm/joint")`)* — `/arm/joint1..6/cmd_pos` + `/arm/gripper/cmd_pos` | `mycobot_interfaces/srv/*` *(agx)* / `sensor_msgs/msg/JointState` / `std_msgs/msg/Float64` *(sim)* | `ArmModule` (`setCoords`/`getCoords`, `ITransport::callArm*` / `publishJointState` / `publishScalar`) |

#### Physical LIMO Steering Modes (`/limo_status.motion_mode`)

| `motion_mode` | Hardware Constant | Chassis LEDs | `robot_sdk::KinematicsType` | Notes |
| :---: | :--- | :--- | :--- | :--- |
| `0` | `MODE_FOUR_DIFF` | Yellow | `KinematicsType::DiffDrive` | Front wheels locked straight; can spin in place (`linear.x = 0`). |
| `1` | `MODE_ACKERMANN` | Green | `KinematicsType::Ackermann` | Car steering; `LimoRobot` & `AckermannStrategy` enforce `|linear.x| >= 0.20 m/s` whenever turning. |
| `2` | `MODE_MCNAMU` | — | `KinematicsType::Holonomic3D` | Omnidirectional (`linear.y` active); requires `use_mcnamu:=true` on `limo_all.launch.py` / `limo_base`. |

### 6.2 BlueROV2 — Gazebo (`bluerov2_ppe`, ROS 2 Jazzy)

| Capability | ROS 2 Topic | Message Type | SDK Component |
| :--- | :--- | :--- | :--- |
| Vehicle odometry | `/bluerov2/odom` (~20 Hz) | `nav_msgs/msg/Odometry` | `BlueRov2Robot::getOdometry` |
| Thruster forces (N) | `/bluerov2/cmd_thruster1..6` | `std_msgs/msg/Float64` | `BlueRov2Robot::setVelocity` / `setThrusters` |
| Camera tilt | `/bluerov2/cmd_tilt` (`-π/3` to `+π/3` rad) | `std_msgs/msg/Float64` | `BlueRov2Robot::setCameraTilt` |
| Ping360 360° sonar | `/bluerov2/sonar` | `sensor_msgs/msg/LaserScan` | `LidarModule("/bluerov2/sonar")` |
| Onboard IMU | `/bluerov2/imu` | `sensor_msgs/msg/Imu` | `ImuModule("/bluerov2/imu")` |
| Front camera | `/bluerov2/image` (`640×400`) | `sensor_msgs/msg/Image` | `CameraModule("/bluerov2/image")` |
| Joint states | `/bluerov2/joint_states` | `sensor_msgs/msg/JointState` | `JointStateModule("/bluerov2/joint_states")` |

#### Verified BlueROV2 Thruster Mixing Matrix (`bluerov2_ppe`)

Derived from `bluerov2_ppe/src/bluerov2_description/urdf/thrusters.xacro` (`T` = thrust magnitude in Newtons, clamped to `±max_thrust_n`):

| Motion | `t1` | `t2` | `t3` | `t4` | `t5` | `t6` |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Forward (`+X`)** | `-T` | `-T` | `-T` | `-T` | `0` | `0` |
| **Backward (`-X`)** | `+T` | `+T` | `+T` | `+T` | `0` | `0` |
| **Strafe Left (`+Y`)** | `-T` | `+T` | `+T` | `-T` | `0` | `0` |
| **Strafe Right (`-Y`)** | `+T` | `-T` | `-T` | `+T` | `0` | `0` |
| **Yaw Left (`+Z`)** | `-T` | `+T` | `-T` | `+T` | `0` | `0` |
| **Yaw Right (`-Z`)** | `+T` | `-T` | `+T` | `-T` | `0` | `0` |
| **Heave Up (`+Z`)** | `0` | `0` | `0` | `0` | `+T` | `-T` |
| **Heave Down (`-Z`)** | `0` | `0` | `0` | `0` | `-T` | `+T` |

Combined 6-DOF mixing equations used in `BlueRov2Robot::setVelocity(cmd)`:
* `Fx = surge_gain_n * cmd.linear.x`, `Fy = sway_gain_n * cmd.linear.y`, `Fz = heave_gain_n * cmd.linear.z`, `Tz = yaw_gain_n * cmd.angular.z`
* `t1 = clamp(-Fx - Fy - Tz)`
* `t2 = clamp(-Fx + Fy + Tz)`
* `t3 = clamp(-Fx + Fy - Tz)`
* `t4 = clamp(-Fx - Fy + Tz)`
* `t5 = clamp(+Fz)`
* `t6 = clamp(-Fz)`

---

## 7. Extensibility Guide (Inside & Outside the Repo)

### 7.1 Enabling Built-In Modules & Running Mode B Sequences

```cpp
#include <iostream>
#include <robot_sdk/robot_sdk.hpp>

int main() {
    auto transport = std::make_shared<robot_sdk::Ros2Transport>();

    // Configure LIMO (default: "/wheel/odom" + ArmCommandMode::Service for agx)
    // For Gazebo limo_ppe, set odom_topic = "/odom" and ArmCommandMode::PerJointScalar
    robot_sdk::LimoConfig cfg;
    cfg.enable_arm = true;
    robot_sdk::LimoRobot limo(transport, cfg);

    if (auto* lidar = limo.lidar()) {
        lidar->onUpdate([](const robot_sdk::LaserScan& scan) {
            if (!scan.ranges.empty()) {
                std::cout << "Min range: " << scan.minRange() << " m\n";
            }
        });
    }

    // Mode B: "move 2m forward, turn 90 deg right, move 1m" (blocking)
    robot_sdk::MotionController ctrl(limo);
    robot_sdk::MotionParams params;
    params.linear_speed = 0.25;
    if (ctrl.moveDistance(2.0, params) == robot_sdk::MotionResult::Succeeded) {
        ctrl.turnAngle(-1.5708, params);
        ctrl.moveDistance(1.0, params);
    }

    // Move myCobot 280 M5 arm safely (lock J2 at 0 deg) & open gripper
    if (auto* arm = limo.arm()) {
        arm->setJointLimitDeg(1, 0.0, 0.0);
        arm->setJointPositionsDeg({20.0, 0.0, -20.0, 15.0, 0.0, 20.0});
        arm->openGripper();
    }
    return 0; // RAII stops LIMO, holds arm position, and shuts down ROS 2 cleanly
}
```

### 7.2 Adding a New Sensor Module (Standard ROS Type vs. Custom ROS Message)

#### Option A — Standard ROS Type (Pure C++17, Zero ROS Headers)

```cpp
#include <robot_sdk/robot_sdk.hpp>

// Reuses LaserScan (e.g., Ping360 sonar or YDLIDAR) to compute closest obstacle distance
class ObstacleDetectorModule : public robot_sdk::SensorModule<robot_sdk::LaserScan> {
public:
    explicit ObstacleDetectorModule(std::string topic = "/scan")
        : SensorModule<robot_sdk::LaserScan>(std::move(topic)) {}

    std::string name() const override { return "obstacle_detector"; }

    void attach(robot_sdk::ITransport& transport) override {
        sub_ = transport.subscribeLaserScan(topic_, [this](const robot_sdk::LaserScan& s) {
            update(s);
        });
    }

    float minRange() const {
        auto scan = latest();
        return scan ? scan->minRange() : 999.0f;
    }
};
```

#### Option B — Custom ROS 2 Message Type Outside the Repo (`ros2_native.hpp` Escape Hatch)

For a brand-new message type not built into `ITransport`:

```cpp
#include <std_msgs/msg/float32.hpp>
#include <robot_sdk/robot_sdk.hpp>
#include <robot_sdk/ros2_native.hpp> // Opt-in escape hatch

class BatteryVoltageModule : public robot_sdk::SensorModule<double> {
public:
    explicit BatteryVoltageModule(std::string topic = "/battery_voltage")
        : SensorModule<double>(std::move(topic)) {}

    std::string name() const override { return "battery_voltage"; }

    void attach(robot_sdk::ITransport& transport) override {
        auto& ros_transport = dynamic_cast<robot_sdk::Ros2Transport&>(transport);
        auto node = robot_sdk::getRos2Node(ros_transport);
        ros_sub_ = node->create_subscription<std_msgs::msg::Float32>(
            topic_, 10, [this](const std_msgs::msg::Float32::SharedPtr msg) {
                update(static_cast<double>(msg->data));
            });
    }

    void detach() override { ros_sub_.reset(); }

private:
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr ros_sub_;
};
```

### 7.3 Adding a New Robot Outside the Repo

#### Option A — Zero-Boilerplate via `GenericRobot`

```cpp
robot_sdk::GenericRobotConfig cfg;
cfg.name          = "turtlebot4";
cfg.cmd_vel_topic = "/tb4/cmd_vel";
cfg.odom_topic    = "/tb4/odom";
cfg.kinematics    = robot_sdk::KinematicsType::DiffDrive;
robot_sdk::GenericRobot tb4(transport, cfg);
```

#### Option B — Custom `IRobot` Subclass + `RobotFactory` Registration

```cpp
class CustomQuadruped : public robot_sdk::IRobot {
public:
    explicit CustomQuadruped(std::shared_ptr<robot_sdk::ITransport> t)
        : IRobot(std::move(t)) {
        subscribeOdometryTopic("/spot/odom");
        registerSafeStop();
    }
    ~CustomQuadruped() override { stop(); }

    void setVelocity(const robot_sdk::Twist& cmd) override {
        transport_->publishTwist("/spot/cmd_vel", cmd);
    }
    void stop() override { setVelocity({}); }
    robot_sdk::KinematicsType kinematics() const override {
        return robot_sdk::KinematicsType::Holonomic3D;
    }
    std::string name() const override { return "custom_quadruped"; }
};

// Register so RobotFactory::instance().create("quadruped", transport) works anywhere
robot_sdk::RobotFactory::instance().registerRobot(
    "quadruped",
    [](auto t) { return std::make_unique<CustomQuadruped>(std::move(t)); });
```

---

## 8. Professor Integration, Examples & Build Guide

### 8.1 Repository Directory Layout

```text
robot_sdk/
├── CMakeLists.txt
├── README.md
├── cmake/
│   └── robot_sdkConfig.cmake.in
├── docs/
│   ├── Robot_SDK_Architecture.md
│   ├── Integration_Guide.md
│   ├── Testing_Guide.md
│   └── diagrams/
├── include/
│   └── robot_sdk/
│       ├── robot_sdk.hpp          # Pure C++17 umbrella header (zero ROS headers)
│       ├── types.hpp
│       ├── transport.hpp
│       ├── modules.hpp
│       ├── robot.hpp
│       ├── robot_factory.hpp
│       ├── motion_controller.hpp
│       └── ros2_native.hpp        # Optional escape hatch (NOT included by robot_sdk.hpp)
├── src/
│   ├── transport/
│   │   ├── ros2_transport.cpp     # ONLY file including rclcpp & ROS 2 msg headers
│   │   └── mock_transport.cpp
│   ├── modules/
│   │   └── modules.cpp
│   ├── robots/
│   │   ├── robot_base.cpp
│   │   ├── limo_robot.cpp
│   │   ├── bluerov2_robot.cpp
│   │   ├── generic_robot.cpp
│   │   └── robot_factory.cpp
│   └── control/
│       ├── motion_controller.cpp
│       ├── diff_drive_strategy.cpp
│       ├── ackermann_strategy.cpp
│       └── holonomic3d_strategy.cpp
├── examples/
│   ├── velocity_demo.cpp
│   ├── waypoint_demo.cpp
│   ├── teleop_demo.cpp
│   ├── arm_demo.cpp
│   ├── arm_teleop_demo.cpp
│   └── external_extension_demo.cpp
└── tests/
    ├── test_transport_and_modules.cpp  # Uses MockTransport (no ROS 2 runtime required)
    ├── test_robots_and_factory.cpp
    └── test_motion_controller.cpp
```

### 8.2 Examples & CLI Reference

All 6 example executables are built into `build/` when `BUILD_EXAMPLES=ON` (default). **AgileX LIMO is the default target** (no `--limo` flag required, and no `--ackermann`/`--diff` overrides since `/limo_status` auto-detects `DiffDrive` vs. `Ackermann` vs. Mecanum `Holonomic3D` on physical `agx`):

| Executable | CLI Flags | Behavior & Key Features |
| :--- | :--- | :--- |
| **`velocity_demo`** | `[--bluerov2] [--sim] [--strafe]` | Mode A 10 Hz velocity streaming + live odom/LiDAR/sonar distance feedback and clean `Ctrl+C` stop. `--strafe` requires Mecanum / `Holonomic3D` mode. |
| **`waypoint_demo`** | `[--bluerov2] [--sim] [--strafe]` | Mode B closed-loop sequence (`moveDistance`, `turnAngle`, `goTo`, `followWaypoints`, `*Async` + `isBusy()`), with a **0.5 s live odometry printer** (`OdomPrinter`) and `--strafe` Mecanum option. |
| **`teleop_demo`** | `[--bluerov2] [--sim] [--strafe] [--fr]` | Interactive raw-terminal `select()` keyboard teleop (QWERTY default or `--fr` AZERTY) with live odom/LiDAR/sonar status and `--strafe` check. |
| **`arm_demo`** | `[--coords] [--joints] [--sim] [--slider]` | Gentle myCobot 280 M5 scripted sequence: `ArmCommandMode::Service` Cartesian coords default (`goHome()`, `getCoords()`, `+20 mm X` / `-20 mm Z` Linear moves, gripper cycle, `goHome()`), or `--joints` (Joint 2 locked at `0°`), `--sim`, `--slider`. |
| **`arm_teleop_demo`** | `[--joints] [--fr] [--sim] [--slider] [--lock-j2]` | Interactive myCobot 280 M5 & gripper keyboard teleop: starts in Cartesian Coords (`Service` mode) with live `m` toggle (`Coords <-> Joints`), QWERTY or `--fr` AZERTY, `--joints`, `--sim`, `--slider`, `--lock-j2`, holding position on exit/`Ctrl+C`. |
| **`external_extension_demo`** | *(none)* | Standalone `MockTransport` demonstration of external `AltitudeModule : SensorModule<double>`, `CustomDroneRobot : IRobot`, `RobotFactory::registerRobot(...)`, and `MotionController` with zero ROS 2 runtime. |

### 8.3 Building & Installing `librobot_sdk.so`

#### Local Machine (`fish`, ROS 2 Jazzy)

```fish
cd /home/vcoliver/Documents/ENIB/SXA/PPE/robot_sdk
bass source /opt/ros/jazzy/setup.bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local
cmake --build build -j
ctest --test-dir build --output-on-failure
sudo cmake --install build
```

#### Physical AgileX LIMO `agx` (`bash`, ROS 2 Foxy)

```bash
# Connect via SSH and select 2 (ROS 2 Foxy) if prompted
source /opt/ros/foxy/setup.bash
source ~/limo_ros2_ws/install/setup.bash  # Enables limo_msgs -> ROBOT_SDK_HAS_LIMO_MSGS=1
cd ~/robot_sdk
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=~/.local
cmake --build build -j
ctest --test-dir build --output-on-failure
cmake --install build
```

### 8.4 Linking in External / Professor C++ Code

Because `librobot_sdk.so` links `rclcpp`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `std_msgs`, and optional `limo_msgs` as **`PRIVATE`** dependencies in CMake, the external project does **not** need `find_package(rclcpp)` or any ROS 2 include paths.

#### Option 1 — `find_package` (Pre-Installed `librobot_sdk.so`)

```cmake
cmake_minimum_required(VERSION 3.16)
project(professor_app LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)

find_package(robot_sdk REQUIRED)

add_executable(professor_app main.cpp)
target_link_libraries(professor_app PRIVATE robot_sdk::robot_sdk)
```

#### Option 2 — `add_subdirectory` (Vendored Source)

```cmake
add_subdirectory(third_party/robot_sdk)
add_executable(professor_app main.cpp)
target_link_libraries(professor_app PRIVATE robot_sdk::robot_sdk)
```

#### Runtime Environment Note

At runtime, the dynamic loader must find `librobot_sdk.so` and the ROS 2 shared libraries (`librclcpp.so`, DDS RMW):
* Source ROS 2 before launching the executable (`bass source /opt/ros/jazzy/setup.bash` in `fish`, or `source /opt/ros/foxy/setup.bash` on `agx`).
* On `agx`, ensure DDS variables match `~/.bashrc` (`ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `ROS_LOCALHOST_ONLY=1`).

---

## 9. Implementation & Verification Matrix

| Phase | Scope & Deliverables | Verification Criteria |
| :--- | :--- | :--- |
| **Phase 1: Core Types & Transport** | `types.hpp`, `transport.hpp`, `ros2_native.hpp`, `Ros2Transport` (PIMPL + Foxy/Jazzy signal handling + `stop_dispatch_mutex_` / `watcher_cv_` + `publishJointState` + optional `limo_msgs` `subscribeLimoMotionMode`), `MockTransport`, CMake shared library (`librobot_sdk.so`) + install config. | Compiles cleanly with `-Wall -Wextra -Wpedantic` on Jazzy (local) and Foxy (`agx`). External test binary links `robot_sdk::robot_sdk` with zero ROS 2 include dirs. `SIGINT` triggers registered stop callbacks 3× before `rclcpp::shutdown()`. |
| **Phase 2: Modules & Robots** | `modules.hpp` (`LidarModule`, `ImuModule`, `CameraModule`, `JointStateModule`, `ArmModule` with `ArmCommandMode::JointState` & `PerJointScalar`), `robot.hpp` (`IRobot`, `LimoRobot`, `BlueRov2Robot`, `GenericRobot`), `RobotFactory`. | `test_transport_and_modules` and `test_robots_and_factory` verify velocity clamping, Ackermann minimum linear speed, BlueROV2 thruster mixing signs (`t1..t6`), RAII `~IRobot()` auto-stop, `ArmModule` joint/gripper state preservation & safety limits, and snapshot/callback thread safety. |
| **Phase 3: Motion Control & Strategies** | `MotionController` (blocking + `*Async` + `cancel()` + `syncStrategyIfNeeded()` + `executeAckermannDistanceLoop()`), `DiffDriveStrategy`, `AckermannStrategy`, `Holonomic3DStrategy`. | `test_motion_controller` verifies `moveDistance`, `turnAngle`, `goTo`, `followWaypoints`, Ackermann non-holonomic & longitudinal loop behavior, runtime strategy sync, timeout handling, and mid-motion `cancel()`. |
| **Phase 4: Sim & Hardware Validation** | 6 examples (`velocity_demo`, `waypoint_demo`, `teleop_demo`, `arm_demo`, `arm_teleop_demo`, `external_extension_demo`), Gazebo Harmonic (`limo_ppe` & `bluerov2_ppe` with `--sim` / `--bluerov2`), and physical LIMO (`agx`) + myCobot 280 M5 via `limo_all.launch.py`. | `limo_ppe` & physical `agx` execute Mode A/B navigation + arm joint/gripper moves; `bluerov2_ppe` executes 6-DOF surge/strafe/heave/yaw + sonar read; `Ctrl+C` zeroes `/cmd_vel` and `/bluerov2/cmd_thruster1..6` while holding arm pose. Clean up lingering Gazebo processes (`pkill -f "gz sim"`) after every sim test. |
