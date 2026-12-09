# External C++ Integration Guide (`robot_sdk`)

This guide is written for external C++ developers integrating `robot_sdk` into an existing C++17 (or newer) application—**without** rewriting the build system as an `ament_cmake` package or exposing `rclcpp` headers to application source files.

---

## 1. Why the Client Project Needs Zero ROS 2 Headers

`robot_sdk` enforces a strict **PIMPL + Hexagonal Architecture** boundary:

1. **Pure C++17 Public Headers:** Including `<robot_sdk/robot_sdk.hpp>` only pulls in standard C++17 headers (`<memory>`, `<vector>`, `<string>`, `<future>`, `<optional>`, etc.) and pure C++17 domain types (`Pose3D`, `Twist`, `Odometry`, `LaserScan`, `ImuData`, `ImageData`, `JointState`, `MotionParams`, `MotionResult`).
2. **PIMPL Encapsulation:** `Ros2Transport` hides `rclcpp::Node`, `SingleThreadedExecutor`, publishers, subscribers, and signal-handling threads behind a `struct Impl;` opaque pointer (`std::unique_ptr<Impl> impl_;`) compiled inside `src/transport/ros2_transport.cpp`.
3. **Private CMake Linkage:** In `CMakeLists.txt`, `rclcpp`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, and `std_msgs` are linked strictly **`PRIVATE`** into the shared library `librobot_sdk.so`. Only `include/` and `Threads::Threads` are exported as `PUBLIC` usage requirements on `robot_sdk::robot_sdk`.

As a result, the external application:
- Does **not** call `find_package(rclcpp)` or `ament_package()`.
- Does **not** receive any ROS 2 `-I` include directories on its compiler command line.
- Cannot hit header/macro collisions with `rclcpp` or ROS 2 message headers.

> **Runtime Note:** The executable still communicates over ROS 2 DDS at runtime via `librobot_sdk.so`, so source the ROS 2 environment (`bass source /opt/ros/jazzy/setup.bash` in `fish`, or `source /opt/ros/foxy/setup.bash` in `bash`) before running the binary so the dynamic linker (`ld.so`) resolves `librclcpp.so` and the RMW middleware.

---

## 2. Linking `robot_sdk` Into an External C++ Project

### Option A — `cmake --install` + `find_package(robot_sdk REQUIRED)` *(Recommended)*

First, build and install `robot_sdk` once (either system-wide into `/usr/local` or user-local into `~/.local`).

**Local machine (`fish`, ROS 2 Jazzy):**
```fish
cd /home/vcoliver/Documents/ENIB/SXA/PPE/robot_sdk
bass source /opt/ros/jazzy/setup.bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr/local
cmake --build build -j
sudo cmake --install build
# Or without sudo into ~/.local:
# cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$HOME/.local
# cmake --build build -j
# cmake --install build
```

**Physical AgileX LIMO `agx` (`bash`, ROS 2 Foxy):**
```bash
source /opt/ros/foxy/setup.bash
source ~/limo_ros2_ws/install/setup.bash
cd ~/robot_sdk
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=~/.local
cmake --build build -j
cmake --install build
```

Now, in the standalone `CMakeLists.txt` (notice **zero** ROS 2 `find_package` calls):

```cmake
cmake_minimum_required(VERSION 3.16)
project(client_app LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(robot_sdk REQUIRED)

add_executable(client_app main.cpp)
target_link_libraries(client_app PRIVATE robot_sdk::robot_sdk)
```

Build the application:
```fish
# If installed to /usr/local:
cmake -S . -B build
cmake --build build -j

# If installed to ~/.local:
cmake -S . -B build -DCMAKE_PREFIX_PATH=$HOME/.local
cmake --build build -j
```

---

### Option B — Vendoring via `add_subdirectory(...)`

If embedding the `robot_sdk` source tree directly inside an external repository (for example, as a git submodule at `third_party/robot_sdk`):

```cmake
cmake_minimum_required(VERSION 3.16)
project(client_app LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Optional: skip building SDK demos and unit tests inside the host project
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_TESTING  OFF CACHE BOOL "" FORCE)

add_subdirectory(third_party/robot_sdk)

add_executable(client_app main.cpp)
target_link_libraries(client_app PRIVATE robot_sdk::robot_sdk)
```

> **Note:** When building with `add_subdirectory`, CMake configures `robot_sdk`'s private ROS 2 dependencies during configure time, so source `/opt/ros/<distro>/setup.bash` in the terminal where `cmake` runs. The `client_app` target still receives **no** ROS 2 include directories.

---

### Option C — Plain `Makefile` or Direct `g++` Command

Once `robot_sdk` is installed (e.g., to `/usr/local` or `~/.local`), a plain C++17 binary can be compiled and linked directly with `g++` or a `Makefile`—no CMake required in the host project.

#### Direct `g++` command

Assuming `PREFIX=/usr/local` (or `PREFIX=$HOME/.local`):

```bash
g++ -std=c++17 -O2 -Wall -Wextra \
    -I/usr/local/include \
    main.cpp \
    -L/usr/local/lib -Wl,-rpath,/usr/local/lib \
    -lrobot_sdk -lpthread \
    -o client_app
```

*(Note: On some Linux distributions with multi-arch library directories, `GNUInstallDirs` installs into `lib/` or `lib/x86_64-linux-gnu/`; check `ls <prefix>/lib*` and match `-L` / `-rpath` accordingly.)*

#### Minimal `Makefile`

```makefile
CXX      := g++
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra
PREFIX   ?= /usr/local

INCLUDES := -I$(PREFIX)/include
LDFLAGS  := -L$(PREFIX)/lib -Wl,-rpath,$(PREFIX)/lib
LDLIBS   := -lrobot_sdk -lpthread

all: client_app

client_app: main.cpp
	$(CXX) $(CXXFLAGS) $(INCLUDES) $< $(LDFLAGS) $(LDLIBS) -o $@

clean:
	rm -f client_app
```

Source ROS 2 before running `./client_app` so the dynamic loader finds `librclcpp.so`.

---

## 3. Adding a Custom Robot Outside the Repository

You have two ways to integrate a new robot platform without modifying `robot_sdk`:

### 3.1 Zero-Boilerplate Configuration (`GenericRobot`)

If your robot accepts standard `geometry_msgs/msg/Twist` commands and publishes `nav_msgs/msg/Odometry`, instantiate `GenericRobot` with `GenericRobotConfig`:

```cpp
#include <iostream>
#include <memory>
#include <robot_sdk/robot_sdk.hpp>

int main() {
    auto transport = std::make_shared<robot_sdk::Ros2Transport>("tb4_app");

    robot_sdk::GenericRobotConfig cfg;
    cfg.name              = "turtlebot4";
    cfg.cmd_vel_topic     = "/tb4/cmd_vel";
    cfg.odom_topic        = "/tb4/odom";
    cfg.scan_topic        = "/tb4/scan"; // Automatically attaches LidarModule if non-empty
    cfg.kinematics        = robot_sdk::KinematicsType::DiffDrive;
    cfg.max_linear_speed  = 0.4;
    cfg.max_angular_speed = 1.2;

    auto robot = robot_sdk::RobotFactory::createGeneric(transport, cfg);
    robot_sdk::MotionController ctrl(*robot);

    auto result = ctrl.moveDistance(1.0);
    std::cout << "Result: " << robot_sdk::toString(result) << "\n";
    return 0;
}
```

### 3.2 Custom `IRobot` Subclass + `RobotFactory` Registration

For robots with custom kinematics, custom actuators, or non-standard command topics, inherit from `robot_sdk::IRobot` and register a creator in `robot_sdk::RobotFactory`:

```cpp
#include <algorithm>
#include <iostream>
#include <memory>
#include <robot_sdk/robot_sdk.hpp>

class CustomRover : public robot_sdk::IRobot {
public:
    explicit CustomRover(std::shared_ptr<robot_sdk::ITransport> transport)
        : IRobot(std::move(transport)) {
        subscribeOdometryTopic("/rover/odom");
        registerSafeStop(); // Ensures stop() runs on Ctrl+C / SIGTERM
    }

    ~CustomRover() override {
        stop(); // Send zero command before base teardown
    }

    std::string name() const override { return "custom_rover"; }

    robot_sdk::KinematicsType kinematics() const override {
        return robot_sdk::KinematicsType::DiffDrive;
    }

    void setVelocity(const robot_sdk::Twist& cmd) override {
        robot_sdk::Twist clamped = cmd;
        clamped.linear.x  = std::clamp(cmd.linear.x,  -0.6, 0.6);
        clamped.angular.z = std::clamp(cmd.angular.z, -1.2, 1.2);
        transport_->publishTwist("/rover/cmd_vel", clamped);
    }

    void stop() override {
        transport_->publishTwist("/rover/cmd_vel", robot_sdk::Twist{});
    }
};

int main() {
    auto transport = std::make_shared<robot_sdk::Ros2Transport>("rover_app");

    // Register externally so any subsystem can create "custom_rover" by name
    robot_sdk::RobotFactory::instance().registerRobot(
        "custom_rover",
        [](std::shared_ptr<robot_sdk::ITransport> t) {
            return std::make_unique<CustomRover>(std::move(t));
        });

    auto rover = robot_sdk::RobotFactory::instance().create("custom_rover", transport);
    robot_sdk::MotionController ctrl(*rover);
    std::cout << "Turn 90 deg: " << robot_sdk::toString(ctrl.turnAngle(1.5708)) << "\n";
    return 0;
}
```

---

## 4. Adding a Custom Sensor Module (`SensorModule<T>`)

To add a custom sensor or domain-specific sensor processor using any transport-supported type (`LaserScan`, `ImuData`, `ImageData`, `JointState`, `Odometry`, or `double`), subclass `robot_sdk::SensorModule<T>`:

- Implement `name()` and `attach(ITransport&)`.
- Store the `SubscriptionHandle` in `sub_` (so `detach()` and RAII destruction unsubscribe cleanly).
- Forward incoming messages to `update(sample)`—`SensorModule<T>` automatically provides thread-safe `latest()`, `hasData()`, and `onUpdate(callback)` (where callbacks are safely invoked outside the internal mutex).

```cpp
#include <iostream>
#include <limits>
#include <memory>
#include <robot_sdk/robot_sdk.hpp>

class ObstacleMonitorModule : public robot_sdk::SensorModule<robot_sdk::LaserScan> {
public:
    explicit ObstacleMonitorModule(std::string topic = "/scan")
        : SensorModule<robot_sdk::LaserScan>(std::move(topic)) {}

    std::string name() const override { return "obstacle_monitor"; }

    void attach(robot_sdk::ITransport& transport) override {
        sub_ = transport.subscribeLaserScan(topic_, [this](const robot_sdk::LaserScan& scan) {
            update(scan); // Stores snapshot & triggers any registered onUpdate() callback
        });
    }

    float closestObstacleMeters() const {
        auto scan = latest();
        if (!scan) {
            return std::numeric_limits<float>::infinity();
        }
        return scan->minRange();
    }
};

int main() {
    auto transport = std::make_shared<robot_sdk::Ros2Transport>();
    robot_sdk::LimoConfig cfg;
    cfg.odom_topic = "/odom";
    cfg.scan_topic = ""; // Disable default LidarModule if attaching a custom one
    robot_sdk::LimoRobot limo(transport, cfg);

    auto& monitor = limo.addModule<ObstacleMonitorModule>("/scan");
    monitor.onUpdate([&](const robot_sdk::LaserScan& scan) {
        if (scan.minRange() < 0.40f) {
            limo.stop(); // Safe to call inside onUpdate() — no lock is held
        }
    });

    std::cout << "Closest obstacle: " << monitor.closestObstacleMeters() << " m\n";
    return 0;
}
```

---

## 5. Optional Escape Hatch: Custom ROS 2 Messages (`ros2_native.hpp`)

If your external application **already** depends on ROS 2 and needs a custom message or service type not built into `ITransport` (for instance, `limo_msgs/msg/LimoStatus` on `agx` or a custom perception message), opt into `<robot_sdk/ros2_native.hpp>`.

This header is **never** included by `<robot_sdk/robot_sdk.hpp>`. It exposes:

```cpp
rclcpp::Node::SharedPtr robot_sdk::getRos2Node(robot_sdk::Ros2Transport& transport);
```

Any subscriptions, publishers, timers, or service clients you create on that `rclcpp::Node::SharedPtr` automatically spin on `Ros2Transport`'s existing `SingleThreadedExecutor`.

### 5.1 CMake Setup (`robot_sdk::ros2_native`)

Request the `ros2_native` component and link `robot_sdk::ros2_native` (along with your custom message package):

```cmake
cmake_minimum_required(VERSION 3.16)
project(client_ros2_native_app LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)

find_package(robot_sdk REQUIRED COMPONENTS ros2_native)
find_package(limo_msgs REQUIRED)

add_executable(client_ros2_native_app main.cpp)
target_link_libraries(client_ros2_native_app PRIVATE
    robot_sdk::ros2_native
    ${limo_msgs_TARGETS} # Or limo_msgs::limo_msgs on newer ROS 2
)
```

*(If using `add_subdirectory(...)`, link `robot_sdk::ros2_native` directly.)*

### 5.2 Custom `SensorModule<T>` Using `ros2_native.hpp`

```cpp
#include <cstdint>
#include <iostream>
#include <memory>
#include <limo_msgs/msg/limo_status.hpp>
#include <robot_sdk/robot_sdk.hpp>
#include <robot_sdk/ros2_native.hpp>

struct LimoTelemetry {
    double battery_voltage = 0.0;
    uint8_t motion_mode = 0;
    uint32_t error_code = 0;
};

class LimoStatusModule : public robot_sdk::SensorModule<LimoTelemetry> {
public:
    explicit LimoStatusModule(std::string topic = "/limo_status")
        : SensorModule<LimoTelemetry>(std::move(topic)) {}

    std::string name() const override { return "limo_status"; }

    void attach(robot_sdk::ITransport& transport) override {
        auto& ros_transport = dynamic_cast<robot_sdk::Ros2Transport&>(transport);
        auto node = robot_sdk::getRos2Node(ros_transport);

        ros_sub_ = node->create_subscription<limo_msgs::msg::LimoStatus>(
            topic_, 10,
            [this](const limo_msgs::msg::LimoStatus::SharedPtr msg) {
                update(LimoTelemetry{
                    msg->battery_voltage,
                    msg->motion_mode,
                    static_cast<uint32_t>(msg->error_code)
                });
            });
    }

    void detach() override {
        ros_sub_.reset();
    }

private:
    rclcpp::Subscription<limo_msgs::msg::LimoStatus>::SharedPtr ros_sub_;
};

int main() {
    auto transport = std::make_shared<robot_sdk::Ros2Transport>("limo_telemetry_app");
    robot_sdk::LimoRobot limo(transport);
    auto& status = limo.addModule<LimoStatusModule>("/limo_status");

    status.onUpdate([](const LimoTelemetry& t) {
        std::cout << "Battery: " << t.battery_voltage
                  << " V | motion_mode=" << static_cast<int>(t.motion_mode) << "\n";
    });
    return 0;
}
```
