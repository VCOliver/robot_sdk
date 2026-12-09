/**
 * @file external_extension_demo.cpp
 * @brief Demonstrates extending robot_sdk completely from external user code.
 *
 * Shows how an external C++ application or third-party codebase can:
 *   1. Define a brand-new sensor module (AltitudeModule : SensorModule<double>)
 *   2. Define a brand-new robot class (CustomDroneRobot : IRobot)
 *   3. Register it dynamically in RobotFactory
 *   4. Control it with MotionController
 *
 * Runs cleanly with MockTransport by default (zero ROS 2 runtime required).
 */

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include <robot_sdk/robot_sdk.hpp>

// =============================================================================
// 1. Custom External Sensor Module (defined outside robot_sdk)
// =============================================================================

/**
 * @brief Example external barometric/laser altitude sensor module.
 */
class AltitudeModule : public robot_sdk::SensorModule<double> {
public:
    explicit AltitudeModule(std::string topic = "/drone/altitude")
        : SensorModule<double>(std::move(topic)) {}

    std::string name() const override { return "altitude"; }

    void attach(robot_sdk::ITransport& transport) override {
        sub_ = transport.subscribeScalar(topic_, [this](double altitude_m) {
            update(altitude_m);
        });
    }

    bool isAirborne(double min_altitude_m = 0.1) const {
        const auto alt = latest();
        return alt.has_value() && *alt >= min_altitude_m;
    }
};

// =============================================================================
// 2. Custom External Robot Class (defined outside robot_sdk)
// =============================================================================

/**
 * @brief Example external 3D aerial drone implementing IRobot.
 */
class CustomDroneRobot : public robot_sdk::IRobot {
public:
    explicit CustomDroneRobot(
        std::shared_ptr<robot_sdk::ITransport> transport,
        std::string cmd_vel_topic = "/drone/cmd_vel",
        std::string odom_topic = "/drone/odom",
        std::string altitude_topic = "/drone/altitude",
        double max_speed = 1.5)
        : IRobot(std::move(transport)),
          cmd_vel_topic_(std::move(cmd_vel_topic)),
          max_speed_(max_speed) {
        subscribeOdometryTopic(odom_topic);
        registerSafeStop();
        addModule<AltitudeModule>(std::move(altitude_topic));
    }

    ~CustomDroneRobot() override {
        stop();
    }

    std::string name() const override { return "custom_drone"; }

    robot_sdk::KinematicsType kinematics() const override {
        return robot_sdk::KinematicsType::Holonomic3D;
    }

    void setVelocity(const robot_sdk::Twist& cmd) override {
        robot_sdk::Twist clamped = cmd;
        clamped.linear.x = std::clamp(clamped.linear.x, -max_speed_, max_speed_);
        clamped.linear.y = std::clamp(clamped.linear.y, -max_speed_, max_speed_);
        clamped.linear.z = std::clamp(clamped.linear.z, -max_speed_, max_speed_);
        clamped.angular.z = std::clamp(clamped.angular.z, -max_speed_, max_speed_);
        transport_->publishTwist(cmd_vel_topic_, clamped);
    }

    void stop() override {
        if (transport_) {
            transport_->publishTwist(cmd_vel_topic_, robot_sdk::Twist{});
        }
    }

    AltitudeModule* altitude() const { return getModule<AltitudeModule>(); }

private:
    std::string cmd_vel_topic_;
    double max_speed_ = 1.5;
};

int main() {
    // Use MockTransport so this demo runs standalone without ROS 2 or Gazebo
    auto mock = std::make_shared<robot_sdk::MockTransport>();

    // 3. Register CustomDroneRobot in RobotFactory from outside robot_sdk
    robot_sdk::RobotFactory::instance().registerRobot(
        "custom_drone",
        [](std::shared_ptr<robot_sdk::ITransport> transport) {
            return std::make_unique<CustomDroneRobot>(std::move(transport));
        });

    // Instantiate via the factory just like built-in robots
    std::unique_ptr<robot_sdk::IRobot> robot =
        robot_sdk::RobotFactory::instance().create("custom_drone", mock);
    if (!robot) {
        std::cerr << "Failed to create custom_drone from RobotFactory.\n";
        return 1;
    }

    std::cout << "Created external robot: " << robot->name()
              << " (kinematics=" << robot_sdk::toString(robot->kinematics()) << ")\n";

    // Access our custom AltitudeModule via IRobot::getModule<T>()
    auto* alt_mod = robot->getModule<AltitudeModule>();
    if (!alt_mod) {
        std::cerr << "AltitudeModule not attached!\n";
        return 1;
    }
    alt_mod->onUpdate([](double alt) {
        // Event-driven callback runs outside internal mutex
        (void)alt;
    });

    // Seed initial odometry and altitude
    robot_sdk::Odometry initial_odom;
    initial_odom.pose = robot_sdk::Pose3D::from2D(0.0, 0.0, 0.0);
    mock->injectOdometry("/drone/odom", initial_odom);
    mock->injectScalar("/drone/altitude", 0.0);

    // Tiny kinematic simulator thread integrating /drone/cmd_vel into /drone/odom and /drone/altitude
    std::atomic<bool> sim_running{true};
    std::thread sim_thread([&]() {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
        double yaw = 0.0;
        constexpr double dt = 0.02; // 50 Hz

        while (sim_running.load()) {
            const auto last_cmd = mock->lastTwist("/drone/cmd_vel").value_or(robot_sdk::Twist{});
            yaw += last_cmd.angular.z * dt;
            x += (last_cmd.linear.x * std::cos(yaw) - last_cmd.linear.y * std::sin(yaw)) * dt;
            y += (last_cmd.linear.x * std::sin(yaw) + last_cmd.linear.y * std::cos(yaw)) * dt;
            z += last_cmd.linear.z * dt;

            robot_sdk::Odometry odom;
            odom.pose.position = {x, y, z};
            odom.pose.orientation = robot_sdk::Quaternion::fromYaw(yaw);
            odom.twist = last_cmd;
            mock->injectOdometry("/drone/odom", odom);
            mock->injectScalar("/drone/altitude", z);

            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    });

    // 4. Drive the external robot with MotionController (automatically picks Holonomic3DStrategy)
    //    Scoped so MotionController is destroyed before robot.reset().
    robot_sdk::MotionResult result = robot_sdk::MotionResult::InvalidGoal;
    {
        robot_sdk::MotionController ctrl(*robot);
        std::cout << "Selected strategy: " << ctrl.strategy().name() << "\n";

        robot_sdk::MotionParams params;
        params.linear_speed = 0.8;
        params.angular_speed = 1.0;
        params.position_tolerance = 0.06;
        params.yaw_tolerance = 0.06;
        params.control_rate_hz = 50.0;
        params.timeout_sec = 5.0;

        robot_sdk::Pose3D goal;
        goal.position = {1.0, 0.5, 1.2};
        goal.orientation = robot_sdk::Quaternion::fromYaw(0.5);

        std::cout << "Navigating CustomDroneRobot to (1.0, 0.5, 1.2) yaw=0.5 rad...\n";
        result = ctrl.goTo(goal, params);
    }

    sim_running.store(false);
    sim_thread.join();

    const auto final_pose = robot->getPose().value_or(robot_sdk::Pose3D{});
    std::cout << std::fixed << std::setprecision(2)
              << "MotionResult: " << robot_sdk::toString(result) << "\n"
              << "Final pose:   (" << final_pose.position.x << ", "
              << final_pose.position.y << ", " << final_pose.position.z
              << ") yaw=" << final_pose.yaw() << " rad\n"
              << "AltitudeMod:  " << alt_mod->latest().value_or(0.0)
              << " m (airborne=" << (alt_mod->isAirborne() ? "yes" : "no") << ")\n";

    // Destroy robot and verify RAII stop() published zero Twist
    robot.reset();
    const auto stop_cmd = mock->lastTwist("/drone/cmd_vel");
    std::cout << "Final published command after RAII destruction: vx="
              << (stop_cmd ? stop_cmd->linear.x : -1.0) << "\n";

    return result == robot_sdk::MotionResult::Succeeded ? 0 : 1;
}
