# `robot_sdk` — C++17 Architecture & Implementation Plan

> **Target Platform:** Linux C++17 shared library (`librobot_sdk.so`) built via CMake  
> **ROS 2 Compatibility:** **ROS 2 Foxy** (Ubuntu 20.04 on physical AgileX LIMO `agx`) & **ROS 2 Jazzy** (Ubuntu 24.04 + Gazebo Harmonic simulations `limo_ppe` and `bluerov2_ppe`)  
> **Primary Goal:** Provide a clean, extensible, ROS-agnostic C++17 SDK that external C++ applications (including professor/research codebases) can link against without ever including `rclcpp` or ROS 2 message headers.

---

## 1. Overview & Design Goals

The `robot_sdk` library evolves the single-file prototype in `Cpp/robot_demo.cpp` into a production-ready, modular C++17 library capable of controlling heterogeneous robots—ground vehicles (AgileX LIMO in 4-wheel differential, Ackermann, or Mecanum mode) and underwater vehicles (BlueROV2 6-DOF)—along with optional sensors (2D LiDAR, Ping360 Sonar, IMU, RGB/Depth Camera) and manipulators (Elephant Robotics myCobot 280 M5 arm + adaptive gripper).

### Key Requirements

| Requirement | Architectural Solution |
| :--- | :--- |
| **Zero ROS 2 header leakage** into external/professor C++ code | **PIMPL** inside `Ros2Transport` + pure C++17 domain types in `<robot_sdk/types.hpp>` |
| **Dual ROS 2 Foxy & Jazzy compatibility** | Standard C++17 only; version-guarded `rclcpp` details (e.g., signal handler init options) confined to `src/transport/ros2_transport.cpp` |
| **Two control modes** (direct velocity + closed-loop goals/waypoints) | **Mode A**: direct `robot->setVelocity(Twist)` (no watchdog); **Mode B**: `MotionController` with blocking and `*Async` (`std::future<MotionResult>`) execution |
| **Guaranteed safe stop on exit and `Ctrl+C`** | RAII `~IRobot()` calls `stop()`; `Ros2Transport` intercepts `SIGINT`/`SIGTERM` before DDS teardown, cancels active motion tasks, and publishes zero commands to all registered robots |
| **Testability without a live ROS 2 graph** | **Hexagonal Architecture** with `ITransport` port and in-memory `MockTransport` adapter for deterministic unit tests |
| **Extensibility from outside the repository** | Inherit `IRobot` (or configure `GenericRobot`), inherit `SensorModule<T>`, register in `RobotFactory`, or use the optional `<robot_sdk/ros2_native.hpp>` escape hatch for custom ROS 2 message types |
| **Sensible defaults for physical hardware** | `LimoConfig::odom_topic` defaults to `"/wheel/odom"` (matching physical `limo_base` on `agx`), configurable to `"/odom"` for Gazebo `limo_ppe` |

### Why PIMPL + Hexagonal Architecture?

1. **ABI & Header Isolation (PIMPL):** External C++ projects often have their own build systems, C++17/20 flags, or dependency trees that clash with `ament_cmake` and `rclcpp` transitive headers. By hiding `rclcpp::Node`, executors, publishers, and subscribers behind a `struct Impl` pointer inside `librobot_sdk.so`, host code compiles with a single `#include <robot_sdk/robot_sdk.hpp>` and zero ROS 2 include directories.
2. **Clean Separation of Concerns (Hexagonal / Ports & Adapters):** Robots, sensor modules, and motion controllers depend only on the abstract `ITransport` interface—never on `rclcpp` directly. This keeps the codebase flat (4 layers), prevents ROS 2 types from bleeding into control algorithms, and enables fast unit testing with `MockTransport`.

---

## 2. System Architecture

`robot_sdk` is organized into **4 flat, unidirectional layers** following Hexagonal Architecture:

1. **Layer 1 — Pure C++17 Domain Types (`types.hpp`)**: Plain data structures (`Pose3D`, `Twist`, `Odometry`, `LaserScan`, `ImuData`, `ImageData`, `JointState`, `MotionResult`, `KinematicsType`) with zero external dependencies.
2. **Layer 2 — Transport Layer (`transport.hpp`)**: The `ITransport` port plus two adapters: `Ros2Transport` (PIMPL + Facade + RAII wrapping `rclcpp` and safe shutdown) and `MockTransport` (in-memory test double).
3. **Layer 3 — Robot & Composable Module Layer (`robot.hpp`, `modules.hpp`, `robot_factory.hpp`)**: `IRobot` base class (`LimoRobot`, `BlueRov2Robot`, `GenericRobot`), `RobotFactory`, and composable `IModule` / `SensorModule<T>` attachments (`LidarModule`, `ImuModule`, `CameraModule`, `ArmModule`).
4. **Layer 4 — Motion Control Layer (`motion_controller.hpp`)**: Closed-loop goal and waypoint execution (`MotionController`) delegating kinematic velocity computation to interchangeable `IMotionStrategy` implementations (`DiffDriveStrategy`, `AckermannStrategy`, `Holonomic3DStrategy`).

![Architecture Overview](diagrams/architecture_overview.png)

```mermaid
flowchart TB
    subgraph Host["External / Professor C++ Application"]
        App["Host Code (#include robot_sdk/robot_sdk.hpp)"]
    end

    subgraph L4["Layer 4: Motion Control (Mode B)"]
        MC["MotionController (Blocking & Async)"]
        Strat["IMotionStrategy (DiffDrive / Ackermann / Holonomic3D)"]
        MC --> Strat
    end

    subgraph L3["Layer 3: Robots & Composable Modules (Mode A)"]
        Factory["RobotFactory"]
        Robot["IRobot (LimoRobot / BlueRov2Robot / GenericRobot)"]
        Mods["IModule (Lidar / Imu / Camera / Arm)"]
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
        Types["types.hpp (Pose3D, Twist, Odometry, LaserScan, ImuData, ImageData, JointState)"]
    end

    subgraph ROS["ROS 2 Runtime (Hidden inside librobot_sdk.so)"]
        Rclcpp["rclcpp::Node + SingleThreadedExecutor + DDS"]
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
| **PIMPL** | `Ros2Transport::Impl` | Completely hides `rclcpp` and ROS 2 message headers from public SDK headers and stabilizes ABI. |
| **Facade** | `Ros2Transport` | Wraps `rclcpp::init`, `Node`, `SingleThreadedExecutor`, publisher caching, and background spinning behind a minimal pure-C++ API. |
| **RAII** | `Ros2Transport`, `IRobot`, `SubscriptionHandle` | Guarantees deterministic cleanup: `~IRobot()` sends zero velocity/thrust; `~Ros2Transport()` stops robots and joins the spin thread cleanly. |
| **Adapter** | `LimoRobot`, `BlueRov2Robot`, `GenericRobot` | Translates uniform domain commands (`Twist`, `stop()`) into robot-specific topics, safety clamps, and thruster mixing matrices. |
| **Composition over Inheritance** | `IRobot` holding `IModule` instances | Avoids a combinatorial explosion of robot subclasses (e.g., `LimoWithLidarAndArm`, `BlueRovWithSonarOnly`); modules are attached at runtime. |
| **Strategy** | `IMotionStrategy` (`DiffDrive`, `Ackermann`, `Holonomic3D`) | Separates goal-tracking loop management (`MotionController`) from robot-specific kinematics (e.g., Ackermann cannot spin in place). |
| **Factory** | `RobotFactory` | Centralizes robot creation by type name and allows external code to register custom `IRobot` types at runtime. |
| **Observer + Thread-Safe Snapshot** | `SensorModule<T>` (`latest()` + `onData(cb)`) | Supports both polling (`latest()`) in synchronous loops and event-driven callbacks (`onData`) without forcing mutexes onto user code. |
| **Escape Hatch** | `include/robot_sdk/ros2_native.hpp` | Allows advanced external users to access `rclcpp::Node::SharedPtr` for brand-new custom ROS 2 messages without polluting `<robot_sdk/robot_sdk.hpp>`. |

---

## 4. Class, Interface & Module Design

![Class Diagram](diagrams/class_diagram.png)

```mermaid
classDiagram
    class ITransport {
        <<interface>>
        +publishTwist(topic, Twist)
        +publishScalar(topic, double)
        +subscribeOdometry(topic, cb) SubscriptionHandle
        +subscribeLaserScan(topic, cb) SubscriptionHandle
        +subscribeImu(topic, cb) SubscriptionHandle
        +subscribeImage(topic, cb) SubscriptionHandle
        +subscribeJointState(topic, cb) SubscriptionHandle
        +registerStopCallback(cb) uint64_t
        +unregisterStopCallback(id)
        +isShutdownRequested() bool
    }

    class Ros2Transport {
        -unique_ptr~Impl~ impl_
        +Ros2Transport(node_name)
        +~Ros2Transport()
        +requestShutdown()
    }

    class MockTransport {
        +injectOdometry(topic, Odometry)
        +lastTwist(topic) optional~Twist~
        +lastScalar(topic) optional~double~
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
        +onData(callback)
    }

    class LidarModule
    class ImuModule
    class CameraModule
    class ArmModule {
        +setJointPositions(angles)
        +setGripper(position)
        +latestJointState() optional~JointState~
    }

    IModule <|.. SensorModule
    SensorModule <|-- LidarModule
    SensorModule <|-- ImuModule
    SensorModule <|-- CameraModule
    IModule <|.. ArmModule

    class IRobot {
        <<abstract>>
        #shared_ptr~ITransport~ transport_
        +setVelocity(Twist)
        +stop()
        +odometry() optional~Odometry~
        +pose() optional~Pose3D~
        +kinematics() KinematicsType
        +addModule~M~(args...) M&
        +getModule~M~() M*
    }

    class LimoRobot {
        +setKinematics(KinematicsType)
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
        +registerType(name, creator)
        +create(name, transport) unique_ptr~IRobot~
    }

    RobotFactory ..> IRobot

    class IMotionStrategy {
        <<interface>>
        +computeVelocity(current, goal, dt) Twist
        +isGoalReached(current, goal, tol) bool
    }

    class DiffDriveStrategy
    class AckermannStrategy
    class Holonomic3DStrategy

    IMotionStrategy <|.. DiffDriveStrategy
    IMotionStrategy <|.. AckermannStrategy
    IMotionStrategy <|.. Holonomic3DStrategy

    class MotionController {
        +moveDistance(meters, speed) MotionResult
        +turnAngle(radians, speed) MotionResult
        +goTo(Pose3D, tol) MotionResult
        +followWaypoints(waypoints) MotionResult
        +moveDistanceAsync(meters, speed) future~MotionResult~
        +goToAsync(Pose3D, tol) future~MotionResult~
        +cancel()
        +isBusy() bool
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
#include <cstdint>
#include <string>
#include <vector>

namespace robot_sdk {

enum class KinematicsType {
    DiffDrive,     // 4-wheel differential / skid-steer (can rotate in place)
    Ackermann,     // Car-like steering (requires linear.x != 0 to turn)
    Mecanum,       // Planar omnidirectional (vx, vy, wz)
    Holonomic3D    // 6-DOF underwater / aerial (vx, vy, vz, wx, wy, wz)
};

struct Pose3D {
    double x = 0.0, y = 0.0, z = 0.0;          // meters
    double roll = 0.0, pitch = 0.0, yaw = 0.0; // radians (ZYX Euler)
};

struct Twist {
    double vx = 0.0, vy = 0.0, vz = 0.0;       // m/s
    double wx = 0.0, wy = 0.0, wz = 0.0;       // rad/s
};

struct Odometry {
    double timestamp_sec = 0.0;
    std::string frame_id;
    Pose3D pose;
    Twist twist;
};

struct LaserScan {
    double timestamp_sec = 0.0;
    float angle_min = 0.0f, angle_max = 0.0f, angle_increment = 0.0f;
    float range_min = 0.0f, range_max = 0.0f;
    std::vector<float> ranges;
    std::vector<float> intensities;
};

struct ImuData {
    double timestamp_sec = 0.0;
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    double ax = 0.0, ay = 0.0, az = 0.0;       // linear acceleration (m/s^2)
    double gx = 0.0, gy = 0.0, gz = 0.0;       // angular velocity (rad/s)
};

struct ImageData {
    double timestamp_sec = 0.0;
    uint32_t width = 0, height = 0, step = 0;
    std::string encoding;                      // e.g. "rgb8", "16UC1", "bgr8"
    std::vector<uint8_t> data;
};

struct JointState {
    double timestamp_sec = 0.0;
    std::vector<std::string> names;
    std::vector<double> positions;
    std::vector<double> velocities;
    std::vector<double> efforts;
};

enum class MotionStatus {
    Reached,
    Cancelled,
    Timeout,
    NoOdometry,
    ShutdownRequested,
    Error
};

struct MotionResult {
    MotionStatus status = MotionStatus::Error;
    Pose3D final_pose;
    double elapsed_sec = 0.0;
    std::string message;
    explicit operator bool() const { return status == MotionStatus::Reached; }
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
#include <robot_sdk/types.hpp>

namespace robot_sdk {

// RAII handle: unsubscribes automatically on destruction.
class SubscriptionHandle {
public:
    SubscriptionHandle() = default;
    explicit SubscriptionHandle(std::function<void()> unsubscribe);
    ~SubscriptionHandle();
    SubscriptionHandle(SubscriptionHandle&&) noexcept;
    SubscriptionHandle& operator=(SubscriptionHandle&&) noexcept;
    SubscriptionHandle(const SubscriptionHandle&) = delete;
    SubscriptionHandle& operator=(const SubscriptionHandle&) = delete;
    void reset();
private:
    std::function<void()> unsubscribe_;
};

class ITransport {
public:
    virtual ~ITransport() = default;

    // Publishing
    virtual void publishTwist(const std::string& topic, const Twist& cmd) = 0;
    virtual void publishScalar(const std::string& topic, double value) = 0;

    // Subscribing
    virtual SubscriptionHandle subscribeOdometry(
        const std::string& topic, std::function<void(const Odometry&)> cb) = 0;
    virtual SubscriptionHandle subscribeLaserScan(
        const std::string& topic, std::function<void(const LaserScan&)> cb) = 0;
    virtual SubscriptionHandle subscribeImu(
        const std::string& topic, std::function<void(const ImuData&)> cb) = 0;
    virtual SubscriptionHandle subscribeImage(
        const std::string& topic, std::function<void(const ImageData&)> cb) = 0;
    virtual SubscriptionHandle subscribeJointState(
        const std::string& topic, std::function<void(const JointState&)> cb) = 0;

    // Coordinated safe-stop hooks (invoked on SIGINT/SIGTERM before DDS teardown)
    virtual uint64_t registerStopCallback(std::function<void()> cb) = 0;
    virtual void unregisterStopCallback(uint64_t id) = 0;
    virtual bool isShutdownRequested() const = 0;
};

struct Ros2TransportOptions {
    std::string node_name = "robot_sdk_node";
    bool install_signal_handlers = true;  // Intercept SIGINT/SIGTERM for safe stop
    int stop_flush_ms = 50;               // Delay after publishing zero commands
};

class Ros2Transport : public ITransport {
public:
    explicit Ros2Transport(const Ros2TransportOptions& opts = {});
    ~Ros2Transport() override;
    Ros2Transport(const Ros2Transport&) = delete;
    Ros2Transport& operator=(const Ros2Transport&) = delete;

    void publishTwist(const std::string& topic, const Twist& cmd) override;
    void publishScalar(const std::string& topic, double value) override;
    SubscriptionHandle subscribeOdometry(const std::string&, std::function<void(const Odometry&)>) override;
    SubscriptionHandle subscribeLaserScan(const std::string&, std::function<void(const LaserScan&)>) override;
    SubscriptionHandle subscribeImu(const std::string&, std::function<void(const ImuData&)>) override;
    SubscriptionHandle subscribeImage(const std::string&, std::function<void(const ImageData&)>) override;
    SubscriptionHandle subscribeJointState(const std::string&, std::function<void(const JointState&)>) override;

    uint64_t registerStopCallback(std::function<void()> cb) override;
    void unregisterStopCallback(uint64_t id) override;
    bool isShutdownRequested() const override;

    void requestShutdown(); // Programmatic trigger of the same safe-stop sequence

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    friend struct Ros2NativeAccess; // Used solely by ros2_native.hpp
};

// In-memory adapter for unit testing robots, modules, and MotionController without ROS 2.
class MockTransport : public ITransport {
public:
    // ... ITransport overrides ...
    void injectOdometry(const std::string& topic, const Odometry& msg);
    void injectLaserScan(const std::string& topic, const LaserScan& msg);
    void triggerShutdown();
    std::optional<Twist> lastTwist(const std::string& topic) const;
    std::optional<double> lastScalar(const std::string& topic) const;
    size_t twistPublishCount(const std::string& topic) const;
};

} // namespace robot_sdk
```

### 4.4 Composable Modules (`include/robot_sdk/modules.hpp`)

```cpp
#pragma once
#include <array>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <vector>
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

    std::optional<T> latest() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return latest_;
    }

    bool hasData() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return latest_.has_value();
    }

    void onData(std::function<void(const T&)> cb) {
        std::lock_guard<std::mutex> lock(mutex_);
        user_cb_ = std::move(cb);
    }

    const std::string& topic() const { return topic_; }

    void detach() override { sub_.reset(); }

protected:
    void handleMessage(const T& msg) {
        std::function<void(const T&)> cb_copy;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_ = msg;
            cb_copy = user_cb_;
        }
        if (cb_copy) cb_copy(msg); // Invoke outside lock to avoid deadlocks
    }

    std::string topic_;
    SubscriptionHandle sub_;
    mutable std::mutex mutex_;
    std::optional<T> latest_;
    std::function<void(const T&)> user_cb_;
};

class LidarModule : public SensorModule<LaserScan> {
public:
    explicit LidarModule(std::string topic = "/scan");
    std::string name() const override { return "lidar"; }
    void attach(ITransport& transport) override;
};

class ImuModule : public SensorModule<ImuData> {
public:
    explicit ImuModule(std::string topic = "/imu");
    std::string name() const override { return "imu"; }
    void attach(ITransport& transport) override;
};

class CameraModule : public SensorModule<ImageData> {
public:
    explicit CameraModule(std::string topic = "/camera/color/image_raw");
    std::string name() const override { return "camera"; }
    void attach(ITransport& transport) override;
};

struct ArmConfig {
    std::array<std::string, 6> joint_cmd_topics = {
        "/arm/joint1/cmd_pos", "/arm/joint2/cmd_pos", "/arm/joint3/cmd_pos",
        "/arm/joint4/cmd_pos", "/arm/joint5/cmd_pos", "/arm/joint6/cmd_pos"
    };
    std::string gripper_cmd_topic = "/arm/gripper/cmd_pos";
    std::string joint_state_topic = "/joint_states";
    double gripper_min = -0.74; // rad
    double gripper_max =  0.15; // rad
};

class ArmModule : public IModule {
public:
    explicit ArmModule(ArmConfig cfg = {});
    std::string name() const override { return "arm"; }
    void attach(ITransport& transport) override;
    void detach() override;

    void setJointPositions(const std::array<double, 6>& rad);
    void setJointPosition(size_t joint_index_0_to_5, double rad);
    void setGripper(double rad);
    std::optional<JointState> latestJointState() const;
private:
    ArmConfig cfg_;
    ITransport* transport_ = nullptr;
    SubscriptionHandle sub_;
    mutable std::mutex mutex_;
    std::optional<JointState> latest_state_;
};

} // namespace robot_sdk
```

### 4.5 Robot Layer (`include/robot_sdk/robot.hpp`)

```cpp
#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <type_traits>
#include <vector>
#include <robot_sdk/modules.hpp>
#include <robot_sdk/transport.hpp>
#include <robot_sdk/types.hpp>

namespace robot_sdk {

class IRobot {
public:
    explicit IRobot(std::shared_ptr<ITransport> transport);
    virtual ~IRobot(); // Calls stop() and unregisters stop callback

    IRobot(const IRobot&) = delete;
    IRobot& operator=(const IRobot&) = delete;

    // Mode A: Direct velocity command (safety-clamped, no watchdog)
    virtual void setVelocity(const Twist& cmd) = 0;
    virtual void stop() = 0;

    virtual KinematicsType kinematics() const = 0;
    virtual std::string name() const = 0;

    std::optional<Odometry> odometry() const;
    std::optional<Pose3D> pose() const;

    // Composable module management
    template <typename M, typename... Args>
    M& addModule(Args&&... args) {
        static_assert(std::is_base_of_v<IModule, M>, "M must inherit IModule");
        auto mod = std::make_unique<M>(std::forward<Args>(args)...);
        mod->attach(*transport_);
        M& ref = *mod;
        std::lock_guard<std::mutex> lock(modules_mutex_);
        modules_.push_back(std::move(mod));
        return ref;
    }

    template <typename M>
    M* getModule() const {
        std::lock_guard<std::mutex> lock(modules_mutex_);
        for (const auto& m : modules_) {
            if (auto* ptr = dynamic_cast<M*>(m.get())) return ptr;
        }
        return nullptr;
    }

    ITransport& transport() { return *transport_; }

protected:
    void subscribeOdometryTopic(const std::string& odom_topic);
    void registerSafeStop(); // Registers stop() with ITransport

    std::shared_ptr<ITransport> transport_;
    SubscriptionHandle odom_sub_;
    uint64_t stop_cb_id_ = 0;
    mutable std::mutex odom_mutex_;
    std::optional<Odometry> latest_odom_;
    mutable std::mutex modules_mutex_;
    std::vector<std::unique_ptr<IModule>> modules_;
};

struct LimoConfig {
    std::string cmd_vel_topic = "/cmd_vel";
    std::string odom_topic    = "/wheel/odom"; // Physical LIMO default; use "/odom" for Gazebo limo_ppe
    KinematicsType kinematics = KinematicsType::DiffDrive;
    double max_linear_speed   = 0.8;   // m/s
    double max_angular_speed  = 1.5;   // rad/s
    double wheelbase          = 0.20;  // m (used by AckermannStrategy)
    double min_turning_radius = 0.50;  // m (Ackermann mode)
};

class LimoRobot : public IRobot {
public:
    LimoRobot(std::shared_ptr<ITransport> transport, LimoConfig cfg = {});
    ~LimoRobot() override;

    void setVelocity(const Twist& cmd) override;
    void stop() override;
    KinematicsType kinematics() const override { return cfg_.kinematics; }
    std::string name() const override { return "limo"; }
    const LimoConfig& config() const { return cfg_; }
    void setKinematics(KinematicsType mode) { cfg_.kinematics = mode; }
private:
    LimoConfig cfg_;
};

struct BlueRov2Config {
    std::string topic_prefix = "/bluerov2";
    std::string odom_topic   = "/bluerov2/odom";
    std::string tilt_topic   = "/bluerov2/cmd_tilt";
    double max_thrust_n      = 20.0;   // N per thruster (T200 clamp)
    double surge_gain_n      = 15.0;   // N per (m/s)
    double sway_gain_n       = 15.0;   // N per (m/s)
    double heave_gain_n      = 15.0;   // N per (m/s)
    double yaw_gain_n        = 10.0;   // N per (rad/s)
    double tilt_min_rad      = -1.047; // -pi/3
    double tilt_max_rad      =  1.047; // +pi/3
};

class BlueRov2Robot : public IRobot {
public:
    BlueRov2Robot(std::shared_ptr<ITransport> transport, BlueRov2Config cfg = {});
    ~BlueRov2Robot() override;

    void setVelocity(const Twist& cmd) override;
    void stop() override;
    KinematicsType kinematics() const override { return KinematicsType::Holonomic3D; }
    std::string name() const override { return "bluerov2"; }

    // BlueROV2-specific controls
    void setThrusters(const std::array<double, 6>& thrusts_n);
    void setCameraTilt(double radians);
private:
    BlueRov2Config cfg_;
    std::array<std::string, 6> thruster_topics_;
};

struct GenericRobotConfig {
    std::string name          = "generic_robot";
    std::string cmd_vel_topic = "/cmd_vel";
    std::string odom_topic    = "/odom";
    KinematicsType kinematics = KinematicsType::DiffDrive;
    double max_linear_speed   = 1.0;
    double max_angular_speed  = 1.5;
};

class GenericRobot : public IRobot {
public:
    GenericRobot(std::shared_ptr<ITransport> transport, GenericRobotConfig cfg = {});
    ~GenericRobot() override;

    void setVelocity(const Twist& cmd) override;
    void stop() override;
    KinematicsType kinematics() const override { return cfg_.kinematics; }
    std::string name() const override { return cfg_.name; }
private:
    GenericRobotConfig cfg_;
};

} // namespace robot_sdk
```

### 4.6 Robot Factory (`include/robot_sdk/robot_factory.hpp`)

```cpp
#pragma once
#include <functional>
#include <memory>
#include <string>
#include <robot_sdk/robot.hpp>

namespace robot_sdk {

class RobotFactory {
public:
    using Creator = std::function<std::unique_ptr<IRobot>(std::shared_ptr<ITransport>)>;

    static RobotFactory& instance();
    void registerType(const std::string& type_name, Creator creator);
    std::unique_ptr<IRobot> create(
        const std::string& type_name, std::shared_ptr<ITransport> transport) const;
};

} // namespace robot_sdk
```

Built-in presets registered automatically: `"limo"` (physical `/wheel/odom`), `"limo_sim"` (Gazebo `/odom`), `"bluerov2"`, and `"generic"`.

### 4.7 Motion Control Layer (`include/robot_sdk/motion_controller.hpp`)

```cpp
#pragma once
#include <atomic>
#include <future>
#include <memory>
#include <mutex>
#include <vector>
#include <robot_sdk/robot.hpp>
#include <robot_sdk/types.hpp>

namespace robot_sdk {

struct GoalTolerance {
    double position_m = 0.05;
    double yaw_rad    = 0.05;
    double timeout_s  = 30.0;
};

class IMotionStrategy {
public:
    virtual ~IMotionStrategy() = default;
    virtual Twist computeVelocity(
        const Pose3D& current, const Pose3D& goal, double dt_sec) = 0;
    virtual bool isGoalReached(
        const Pose3D& current, const Pose3D& goal, const GoalTolerance& tol) const = 0;
};

class DiffDriveStrategy   : public IMotionStrategy { /* ... */ };
class AckermannStrategy   : public IMotionStrategy { /* ... */ };
class Holonomic3DStrategy : public IMotionStrategy { /* ... */ };

class MotionController {
public:
    // Automatically picks DiffDrive / Ackermann / Holonomic3D from robot.kinematics()
    explicit MotionController(IRobot& robot, double control_rate_hz = 20.0);
    MotionController(IRobot& robot, std::unique_ptr<IMotionStrategy> strategy,
                     double control_rate_hz = 20.0);
    ~MotionController(); // Cancels active motion and joins worker thread

    // Blocking Mode B API (default)
    MotionResult moveDistance(double meters, double speed_mps = 0.25,
                              const GoalTolerance& tol = {});
    MotionResult turnAngle(double radians, double angular_speed = 0.5,
                           const GoalTolerance& tol = {});
    MotionResult goTo(const Pose3D& goal, const GoalTolerance& tol = {});
    MotionResult followWaypoints(const std::vector<Pose3D>& waypoints,
                                 const GoalTolerance& tol = {});

    // Non-blocking Mode B API
    std::future<MotionResult> moveDistanceAsync(double meters, double speed_mps = 0.25,
                                                const GoalTolerance& tol = {});
    std::future<MotionResult> turnAngleAsync(double radians, double angular_speed = 0.5,
                                             const GoalTolerance& tol = {});
    std::future<MotionResult> goToAsync(const Pose3D& goal, const GoalTolerance& tol = {});
    std::future<MotionResult> followWaypointsAsync(const std::vector<Pose3D>& waypoints,
                                                   const GoalTolerance& tol = {});

    void cancel();
    bool isBusy() const;

private:
    IRobot& robot_;
    std::unique_ptr<IMotionStrategy> strategy_;
    double control_rate_hz_;
    uint64_t stop_cb_id_ = 0;
    std::atomic<bool> cancel_requested_{false};
    std::atomic<bool> busy_{false};
    mutable std::mutex task_mutex_;
};

} // namespace robot_sdk
```

### 4.8 Optional Escape Hatch (`include/robot_sdk/ros2_native.hpp`)

Never included by `robot_sdk.hpp`. Only for external projects that already depend on ROS 2 and want to publish/subscribe a brand-new custom ROS 2 message type (such as `limo_msgs/msg/LimoStatus`) on the SDK's existing `rclcpp::Node`:

```cpp
#pragma once
#include <rclcpp/rclcpp.hpp>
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
    Robot->>Robot: Safety clamp / thruster mixing
    Robot->>Trans: publishTwist / publishScalar
    Trans->>ROS: pub->publish(msg)

    Note over User,ROS: Mode B: Closed-Loop Goal (Blocking or Async)
    User->>MC: goTo(target) or goToAsync(target)
    loop at 20 Hz until reached or cancelled
        ROS-->>Trans: Odometry callback (Executor Thread)
        Trans-->>Robot: Update latest_odom_ snapshot
        MC->>Robot: pose()
        MC->>MC: strategy->computeVelocity(pose, goal, dt)
        MC->>Robot: setVelocity(cmd)
        Robot->>Trans: publishTwist / publishScalar
        Trans->>ROS: pub->publish(msg)
    end
    MC->>Robot: stop()
    MC-->>User: MotionResult (Reached)

    Note over User,ROS: Guaranteed Safe Shutdown on Ctrl+C (SIGINT / SIGTERM)
    Sig->>Trans: SIGINT caught (rclcpp signal handler disabled)
    Trans->>Trans: shutdown_requested_ = true
    Trans->>MC: stopCallback() -> cancel()
    MC-->>User: MotionResult (ShutdownRequested)
    Trans->>Robot: stopCallback() -> stop()
    Robot->>Trans: publish zero Twist / zero Thrusters
    Trans->>ROS: pub->publish(zero_msg) while DDS is still live
    Trans->>Trans: sleep(stop_flush_ms = 50 ms)
    Trans->>ROS: executor_->cancel(), rclcpp::shutdown()
```

### 5.1 Control Modes

* **Mode A — Direct Velocity (`robot->setVelocity(cmd)`)**:
  * Publishes immediately to the transport after applying robot-specific safety clamps (e.g., `max_linear_speed`, `max_angular_speed`, or `max_thrust_n`).
  * **No internal watchdog timer**: `robot_sdk` does not artificially zero out commands on a timer. If your application holds a velocity on the physical LIMO (`limo_base`), remember that the *hardware driver* has its own watchdog and expects `/cmd_vel` at ~10 Hz (just like `Cpp/robot_teleop.cpp`).
* **Mode B — Closed-Loop Goals & Sequences (`MotionController`)**:
  * Runs a deterministic 20 Hz control loop reading `robot.pose()` and commanding `robot.setVelocity(...)`.
  * Supports sequential navigation such as `"move 2m forward, then 1m right"` via chained blocking calls (`moveDistance(2.0); turnAngle(-M_PI/2); moveDistance(1.0);`) or `followWaypoints(...)`.
  * **Blocking by default**: Calls return a `MotionResult` once the goal is reached, timed out, or cancelled, and always call `robot.stop()` before returning.
  * **Non-blocking (`*Async`)**: Launches the same control loop on a managed worker thread and returns `std::future<MotionResult>`. Call `cancel()` at any time to abort safely and stop the robot, or `isBusy()` to check status.

### 5.2 Kinematic Strategies

| Strategy | Used By | Behavior |
| :--- | :--- | :--- |
| **`DiffDriveStrategy`** | LIMO (`MODE_FOUR_DIFF`), `limo_ppe`, `GenericRobot` | Rotate-in-place toward bearing when heading error exceeds threshold, then proportional linear + angular drive to target, then optional final yaw alignment. |
| **`AckermannStrategy`** | LIMO (`MODE_ACKERMANN`) | Enforces non-holonomic constraint (`linear.x != 0` whenever `angular.z != 0`) and `min_turning_radius` (`0.50 m`). Uses pure-pursuit curvature steering; supports reversing arcs if target is behind or inside minimum turning radius. |
| **`Holonomic3DStrategy`** | BlueROV2, LIMO (`MODE_MCNAMU`) | Independent proportional control on `x`, `y`, `z` (transformed into body frame) and `yaw`, enabling simultaneous surge, strafe, heave, and yaw. |

### 5.3 Thread-Safety Model

1. **Executor Thread** (`Ros2Transport`): Runs `rclcpp::executors::SingleThreadedExecutor::spin()` to process incoming ROS 2 subscriptions.
2. **Snapshot Locks**: Every `SensorModule<T>` and `IRobot::latest_odom_` guards its latest value with a short-lived `std::mutex`. User callbacks (`onData`) are copied under the lock and invoked *outside* the lock to prevent deadlocks if a callback calls `setVelocity()`.
3. **Motion Exclusivity**: `MotionController` uses `task_mutex_` and `std::atomic<bool> busy_` so only one closed-loop task runs on a given robot at a time; starting a new task while busy either returns `MotionStatus::Error` or waits cleanly after `cancel()`.
4. **Publisher Cache**: `Ros2Transport::Impl` protects its lazy publisher maps (`twist_pubs_`, `scalar_pubs_`) with a mutex so publishers can be created safely from any thread.

### 5.4 Guaranteed Safe Stop on Exit & `Ctrl+C` (Foxy vs. Jazzy)

By default, `rclcpp::init()` installs its own `SIGINT` handler that immediately tears down the ROS 2 context and DDS middleware. If that happens, any `stop()` call inside a destructor or signal handler fails silently because DDS can no longer transmit the zero command—leaving a robot moving!

`Ros2Transport` prevents this using a **4-step safe-stop sequence**:

1. **Disable `rclcpp`'s built-in signal handler** during `rclcpp::init`:
   * **ROS 2 Jazzy**: Pass `rclcpp::InitOptions` with `opts.shutdown_on_signal = false` (or `rclcpp::SignalHandlerOptions::None`).
   * **ROS 2 Foxy**: Pass `rclcpp::InitOptions` with `opts.shutdown_on_sigint = false` (guarded via `#if RCLCPP_VERSION_MAJOR >= 21` / CMake feature check inside `ros2_transport.cpp`).
2. **Install a POSIX-safe signal handler** (writing a byte to a self-pipe / setting `sig_atomic_t`) monitored by a lightweight watcher thread in `Ros2Transport::Impl`.
3. **Execute registered stop callbacks while DDS is still alive**:
   * Set `shutdown_requested_ = true`.
   * Invoke all registered `MotionController::cancel()` callbacks first (stopping any 20 Hz loop from sending another non-zero command).
   * Invoke all registered `IRobot::stop()` callbacks (publishing zero `Twist` or zero thruster forces).
   * Sleep `stop_flush_ms` (default `50 ms`) so DDS flushes the zero packets over the wire/localhost.
4. **Tear down ROS 2 cleanly**: Cancel `SingleThreadedExecutor`, join the spin thread, clear publishers/subscribers, and call `rclcpp::shutdown()`.

If the program exits normally (without `Ctrl+C`), RAII guarantees the same safety: `~MotionController()` cancels and joins any async task, `~IRobot()` calls `stop()` and unregisters its callback, and `~Ros2Transport()` shuts down ROS 2 after all robots have stopped.

---

## 6. Robot Configurations & ROS 2 Topic Mapping

### 6.1 AgileX LIMO — Physical (`agx`, ROS 2 Foxy) vs. Gazebo (`limo_ppe`, ROS 2 Jazzy)

| Capability | Physical LIMO (`agx`, Foxy) | Gazebo LIMO (`limo_ppe`, Jazzy) | ROS 2 Message Type | SDK Component |
| :--- | :--- | :--- | :--- | :--- |
| Base velocity | `/cmd_vel` | `/cmd_vel` | `geometry_msgs/msg/Twist` | `LimoRobot::setVelocity` |
| Odometry | **`/wheel/odom`** *(SDK default)* | **`/odom`** *(via `LimoConfig`)* | `nav_msgs/msg/Odometry` | `LimoRobot::odometry` |
| 2D LiDAR | `/scan` (YDLIDAR T-mini Pro, `-110°..+110°`) | `/scan` (360° GPU LiDAR, 10 Hz) | `sensor_msgs/msg/LaserScan` | `LidarModule` |
| IMU | `/imu` | *(not present in `limo_ppe`)* | `sensor_msgs/msg/Imu` | `ImuModule` |
| RGB Camera | `/camera/color/image_raw` (`640×480`, `rgb8`) | *(not present in `limo_ppe`)* | `sensor_msgs/msg/Image` | `CameraModule` |
| Depth Camera | `/camera/depth/image_raw` (`640×400`, `16UC1`) | *(not present in `limo_ppe`)* | `sensor_msgs/msg/Image` | `CameraModule` |
| Joint states | `/joint_states` *(when arm driver runs)* | `/joint_states` (4 wheels + 6 arm + 6 gripper) | `sensor_msgs/msg/JointState` | `ArmModule` |
| Arm commands | Services (`/set_angles`, `/set_gripper`) | `/arm/joint1..6/cmd_pos`, `/arm/gripper/cmd_pos` | `std_msgs/msg/Float64` | `ArmModule` |
| Telemetry | `/limo_status` (`battery_voltage`, `motion_mode`) | — | `limo_msgs/msg/LimoStatus` | Custom module via `ros2_native.hpp` |

#### Physical LIMO Steering Modes (`/limo_status.motion_mode`)

| `motion_mode` | Hardware Constant | Chassis LEDs | `robot_sdk::KinematicsType` | Notes |
| :---: | :--- | :--- | :--- | :--- |
| `0` | `MODE_FOUR_DIFF` | Yellow | `KinematicsType::DiffDrive` | Front wheels locked straight; can spin in place (`linear.x = 0`). |
| `1` | `MODE_ACKERMANN` | Green | `KinematicsType::Ackermann` | Car steering; requires `linear.x != 0` together with `angular.z != 0` (`min_turning_radius ≈ 0.50 m`). |
| `2` | `MODE_MCNAMU` | — | `KinematicsType::Mecanum` | Omnidirectional (`linear.y` active); requires `use_mcnamu:=true` on launch. |

### 6.2 BlueROV2 — Gazebo (`bluerov2_ppe`, ROS 2 Jazzy)

| Capability | ROS 2 Topic | Message Type | SDK Component |
| :--- | :--- | :--- | :--- |
| Vehicle odometry | `/bluerov2/odom` (~20 Hz) | `nav_msgs/msg/Odometry` | `BlueRov2Robot::odometry` |
| Thruster forces (N) | `/bluerov2/cmd_thruster1..6` | `std_msgs/msg/Float64` | `BlueRov2Robot::setVelocity` / `setThrusters` |
| Camera tilt | `/bluerov2/cmd_tilt` (`-π/3` to `+π/3` rad) | `std_msgs/msg/Float64` | `BlueRov2Robot::setCameraTilt` |
| Ping360 360° sonar | `/bluerov2/sonar` | `sensor_msgs/msg/LaserScan` | `LidarModule("/bluerov2/sonar")` |
| Onboard IMU | `/bluerov2/imu` | `sensor_msgs/msg/Imu` | `ImuModule("/bluerov2/imu")` |
| Front camera | `/bluerov2/image` (`640×400`) | `sensor_msgs/msg/Image` | `CameraModule("/bluerov2/image")` |
| Joint states | `/bluerov2/joint_states` | `sensor_msgs/msg/JointState` | Custom `SensorModule<JointState>` |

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
* `Fx = surge_gain_n * cmd.vx`, `Fy = sway_gain_n * cmd.vy`, `Fz = heave_gain_n * cmd.vz`, `Tz = yaw_gain_n * cmd.wz`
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

    // Configure LIMO for Gazebo simulation (physical LIMO uses default "/wheel/odom")
    robot_sdk::LimoConfig cfg;
    cfg.odom_topic = "/odom";
    robot_sdk::LimoRobot limo(transport, cfg);

    // Attach optional modules dynamically
    auto& lidar = limo.addModule<robot_sdk::LidarModule>("/scan");
    auto& arm   = limo.addModule<robot_sdk::ArmModule>();

    lidar.onData([](const robot_sdk::LaserScan& scan) {
        if (!scan.ranges.empty()) {
            std::cout << "Front range: " << scan.ranges.front() << " m\n";
        }
    });

    // Mode B: "move 2m forward, then 1m right" (blocking)
    robot_sdk::MotionController ctrl(limo);
    if (ctrl.moveDistance(2.0, 0.30)) {
        ctrl.turnAngle(-1.5708, 0.5);
        ctrl.moveDistance(1.0, 0.30);
    }

    // Move myCobot arm & open gripper
    arm.setJointPositions({0.0, -0.4, 0.6, 0.0, 0.3, 0.0});
    arm.setGripper(0.10);
    return 0; // RAII automatically stops LIMO and shuts down ROS 2 cleanly
}
```

### 7.2 Adding a New Sensor Module (Standard ROS Type vs. Custom ROS Message)

#### Option A — Standard ROS Type (Pure C++17, Zero ROS Headers)

```cpp
#include <algorithm>
#include <robot_sdk/robot_sdk.hpp>

// Reuses LaserScan (e.g., Ping360 sonar or YDLIDAR) to compute closest obstacle distance
class ObstacleDetectorModule : public robot_sdk::SensorModule<robot_sdk::LaserScan> {
public:
    explicit ObstacleDetectorModule(std::string topic = "/scan")
        : SensorModule<robot_sdk::LaserScan>(std::move(topic)) {}

    std::string name() const override { return "obstacle_detector"; }

    void attach(robot_sdk::ITransport& transport) override {
        sub_ = transport.subscribeLaserScan(topic_, [this](const robot_sdk::LaserScan& s) {
            handleMessage(s);
        });
    }

    double minRange() const {
        auto scan = latest();
        if (!scan || scan->ranges.empty()) return 999.0;
        return *std::min_element(scan->ranges.begin(), scan->ranges.end());
    }
};
```

#### Option B — Custom ROS 2 Message Type Outside the Repo (`ros2_native.hpp` Escape Hatch)

For a brand-new message type not built into `ITransport` (for example, `limo_msgs/msg/LimoStatus` on `agx`):

```cpp
#include <limo_msgs/msg/limo_status.hpp>
#include <robot_sdk/robot_sdk.hpp>
#include <robot_sdk/ros2_native.hpp> // Opt-in escape hatch

struct LimoTelemetry { double battery_v = 0.0; uint8_t motion_mode = 0; };

class LimoStatusModule : public robot_sdk::SensorModule<LimoTelemetry> {
public:
    explicit LimoStatusModule(std::string topic = "/limo_status")
        : SensorModule<LimoTelemetry>(std::move(topic)) {}

    std::string name() const override { return "limo_status"; }

    void attach(robot_sdk::ITransport& transport) override {
        auto& ros_transport = dynamic_cast<robot_sdk::Ros2Transport&>(transport);
        auto node = robot_sdk::getRos2Node(ros_transport);
        ros_sub_ = node->create_subscription<limo_msgs::msg::LimoStatus>(
            topic_, 10, [this](const limo_msgs::msg::LimoStatus::SharedPtr msg) {
                handleMessage({msg->battery_voltage, msg->motion_mode});
            });
    }

    void detach() override { ros_sub_.reset(); }

private:
    rclcpp::Subscription<limo_msgs::msg::LimoStatus>::SharedPtr ros_sub_;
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
        return robot_sdk::KinematicsType::Mecanum;
    }
    std::string name() const override { return "custom_quadruped"; }
};

// Register so RobotFactory::instance().create("quadruped", transport) works anywhere
robot_sdk::RobotFactory::instance().registerType(
    "quadruped",
    [](auto t) { return std::make_unique<CustomQuadruped>(std::move(t)); });
```

---

## 8. Professor Integration & Build Guide

### 8.1 Repository Directory Layout

```text
robot_sdk/
├── CMakeLists.txt
├── cmake/
│   └── robot_sdkConfig.cmake.in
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
│   ├── limo_square.cpp
│   ├── bluerov2_dive.cpp
│   └── teleop_sdk.cpp
└── tests/
    ├── test_robots.cpp            # Uses MockTransport (no ROS 2 runtime required)
    ├── test_modules.cpp
    └── test_motion_controller.cpp
```

### 8.2 Building & Installing `librobot_sdk.so`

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
source ~/limo_ros2_ws/install/setup.bash
cd ~/robot_sdk
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=~/.local
cmake --build build -j
cmake --install build
```

### 8.3 Linking in External / Professor C++ Code

Because `librobot_sdk.so` links `rclcpp`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, and `std_msgs` as **`PRIVATE`** dependencies in CMake, the external project does **not** need `find_package(rclcpp)` or any ROS 2 include paths.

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

## 9. Phased Implementation & Verification Plan

| Phase | Scope & Deliverables | Verification Criteria |
| :--- | :--- | :--- |
| **Phase 1: Core Types & Transport** | `types.hpp`, `transport.hpp`, `ros2_native.hpp`, `Ros2Transport` (PIMPL + Foxy/Jazzy signal handling), `MockTransport`, CMake shared library (`librobot_sdk.so`) + install config. | Compiles cleanly with `-Wall -Wextra` on Jazzy (local) and Foxy (`agx`). External test binary links `robot_sdk::robot_sdk` with zero ROS 2 include dirs. `SIGINT` triggers registered stop callbacks before `rclcpp::shutdown()`. |
| **Phase 2: Modules & Robots** | `modules.hpp` (`LidarModule`, `ImuModule`, `CameraModule`, `ArmModule`), `robot.hpp` (`IRobot`, `LimoRobot`, `BlueRov2Robot`, `GenericRobot`), `RobotFactory`. | Unit tests with `MockTransport` verify velocity clamping, BlueROV2 thruster mixing signs (`t1..t6`), RAII `~IRobot()` auto-stop, and module snapshot/callback thread safety. |
| **Phase 3: Motion Control & Strategies** | `MotionController` (blocking + `*Async` + `cancel()`), `DiffDriveStrategy`, `AckermannStrategy`, `Holonomic3DStrategy`. | Simulated odometry unit tests with `MockTransport` verify `moveDistance`, `turnAngle`, `goTo`, `followWaypoints`, Ackermann non-holonomic constraints, timeout handling, and mid-motion `cancel()`. |
| **Phase 4: Sim & Hardware Validation** | Examples (`limo_square.cpp`, `bluerov2_dive.cpp`, `teleop_sdk.cpp`), Gazebo Harmonic runs (`limo_ppe` & `bluerov2_ppe`), and physical LIMO (`agx`) dry-run + floor test. | `limo_ppe` executes 2m forward + 1m right + arm pose; `bluerov2_ppe` executes surge/strafe/heave/yaw + sonar read; `Ctrl+C` leaves `/cmd_vel` and `/bluerov2/cmd_thruster1..6` at `0.0`. Clean up lingering Gazebo processes (`pkill -f "gz sim"`) after every sim test. |
