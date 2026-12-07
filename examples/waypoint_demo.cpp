/**
 * @file waypoint_demo.cpp
 * @brief Mode B closed-loop motion demo (blocking sequence + non-blocking async).
 *
 * Demonstrates:
 *   1. Blocking closed-loop sequence: move 2m forward, turn 90 deg right, move 1m forward.
 *   2. Non-blocking *Async execution with isBusy() polling, std::future<MotionResult>,
 *      and clean Ctrl+C cancellation via MotionController::cancel().
 *
 * Usage:
 *   ./waypoint_demo [--bluerov2] [--sim] [--strafe]
 */

#include <atomic>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include <robot_sdk/robot_sdk.hpp>

namespace {

constexpr double kPi = 3.14159265358979323846;

/**
 * @brief RAII helper that prints live odometry every 0.5 seconds on a background thread.
 */
class OdomPrinter {
public:
    OdomPrinter(const robot_sdk::IRobot& robot, const robot_sdk::ITransport& transport)
        : robot_(robot), transport_(transport) {
        thread_ = std::thread([this]() { run(); });
    }

    ~OdomPrinter() {
        stop();
    }

    void stop() {
        stop_.store(true);
        if (thread_.joinable()) {
            thread_.join();
        }
    }

private:
    void run() {
        using namespace std::chrono_literals;
        while (!stop_.load() && !transport_.isShutdownRequested()) {
            if (const auto odom = robot_.getOdometry()) {
                const double yaw_rad = odom->pose.yaw();
                const double yaw_deg = yaw_rad * (180.0 / kPi);
                std::cout << std::fixed << std::setprecision(2)
                          << "  [odom] pos=("
                          << odom->pose.position.x << ", "
                          << odom->pose.position.y << ") m  yaw="
                          << yaw_rad << " rad (" << yaw_deg << " deg)  vel=("
                          << odom->twist.linear.x << " m/s, "
                          << odom->twist.angular.z << " rad/s)\n"
                          << std::flush;
            }
            for (int i = 0; i < 10 && !stop_.load() && !transport_.isShutdownRequested(); ++i) {
                std::this_thread::sleep_for(50ms);
            }
        }
    }

    const robot_sdk::IRobot& robot_;
    const robot_sdk::ITransport& transport_;
    std::atomic<bool> stop_{false};
    std::thread thread_;
};

void printUsage(const char* prog) {
    std::cout << "Usage: " << prog << " [--bluerov2] [--sim] [--strafe]\n"
              << "  (default)   Control an AgileX LIMO (odom=/wheel/odom, auto-detects mode from /limo_status)\n"
              << "  --bluerov2  Control a BlueROV2 underwater vehicle\n"
              << "  --sim       Use Gazebo sim odometry (/odom) for LIMO\n"
              << "  --strafe    Strafe 1m right instead of turning (requires Mecanum / Holonomic3D mode; errors otherwise)\n";
}

bool waitForFirstOdometry(
    const robot_sdk::IRobot& robot,
    const robot_sdk::ITransport& transport,
    std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline && !transport.isShutdownRequested()) {
        if (robot.getOdometry().has_value()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return robot.getOdometry().has_value();
}

void waitForLimoKinematics(
    const robot_sdk::LimoRobot& limo,
    const robot_sdk::ITransport& transport,
    std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline && !transport.isShutdownRequested()) {
        if (limo.hasDetectedKinematics()) {
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
}

} // namespace

int main(int argc, char** argv) {
    bool use_bluerov2 = false;
    bool use_sim = false;
    bool use_strafe = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--limo") {
            use_bluerov2 = false;
        } else if (arg == "--bluerov2") {
            use_bluerov2 = true;
        } else if (arg == "--sim") {
            use_sim = true;
        } else if (arg == "--strafe") {
            use_strafe = true;
        } else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else {
            std::cerr << "Unknown option: " << arg << "\n";
            printUsage(argv[0]);
            return 1;
        }
    }

    auto transport = std::make_shared<robot_sdk::Ros2Transport>("robot_sdk_waypoint_demo");

    std::unique_ptr<robot_sdk::IRobot> robot;
    robot_sdk::LimoRobot* limo_ptr = nullptr;
    if (use_bluerov2) {
        robot = robot_sdk::RobotFactory::createBlueRov2(transport);
    } else {
        robot_sdk::LimoConfig cfg;
        if (use_sim) {
            cfg.odom_topic = "/odom";
        }
        auto limo = robot_sdk::RobotFactory::createLimo(transport, cfg);
        limo_ptr = limo.get();
        robot = std::move(limo);
    }

    std::cout << "Waiting for initial odometry on " << robot->name() << "...\n";
    if (!waitForFirstOdometry(*robot, *transport, std::chrono::seconds(5))) {
        std::cerr << "No odometry received within 5 s. Is the robot/simulation running?\n";
        return 1;
    }

    if (limo_ptr != nullptr && limo_ptr->config().auto_detect_kinematics) {
        waitForLimoKinematics(*limo_ptr, *transport, std::chrono::milliseconds(800));
        if (limo_ptr->hasDetectedKinematics()) {
            std::cout << "Detected kinematics from /limo_status: "
                      << robot_sdk::toString(limo_ptr->kinematics()) << "\n";
        } else {
            std::cout << "Kinematics: " << robot_sdk::toString(limo_ptr->kinematics())
                      << " (no /limo_status detected)\n";
        }
    } else {
        std::cout << "Kinematics: " << robot_sdk::toString(robot->kinematics()) << "\n";
    }

    if (use_strafe && robot->kinematics() != robot_sdk::KinematicsType::Holonomic3D) {
        std::cerr << "Error: --strafe requires Mecanum (Holonomic3D) mode, but current kinematics is "
                  << robot_sdk::toString(robot->kinematics()) << ".\n"
                  << "On AgileX LIMO, mount Mecanum wheels and launch limo_base with use_mcnamu:=true.\n";
        return 1;
    }

    robot_sdk::MotionController ctrl(*robot);
    robot_sdk::MotionParams params;
    params.linear_speed = 0.25;
    params.angular_speed = 0.5;
    params.min_ackermann_linear_speed = 0.20;
    params.position_tolerance = 0.08;
    params.yaw_tolerance = 0.08;
    params.timeout_sec = 30.0;

    if (robot->kinematics() == robot_sdk::KinematicsType::Ackermann) {
        std::cout << "Ackermann mode active — turns will drive a forward arc at >= "
                  << params.min_ackermann_linear_speed << " m/s.\n";
    }

    // Print live odometry every 0.5 s across both blocking and async steps.
    OdomPrinter odom_printer(*robot, *transport);

    // -------------------------------------------------------------------------
    // Part 1: Blocking Mode B sequence
    // -------------------------------------------------------------------------
    if (use_strafe) {
        std::cout << "\n=== Part 1: Blocking sequence (2m forward -> strafe 1m right) ===\n";
    } else {
        std::cout << "\n=== Part 1: Blocking sequence (2m forward -> turn 90 deg right -> 1m forward) ===\n";
    }

    auto res = ctrl.moveDistance(2.0, params);
    std::cout << "Step 1 (moveDistance 2.0m): " << robot_sdk::toString(res) << "\n";
    if (res != robot_sdk::MotionResult::Succeeded || transport->isShutdownRequested()) {
        return res == robot_sdk::MotionResult::Cancelled ? 0 : 1;
    }

    if (use_strafe) {
        const auto cur_pose = robot->getPose();
        if (!cur_pose.has_value()) {
            std::cerr << "Lost odometry before strafe step.\n";
            return 1;
        }
        const double yaw = cur_pose->yaw();
        // Body -Y (right) in world frame is (+sin(yaw), -cos(yaw)).
        robot_sdk::Pose3D strafe_goal = *cur_pose;
        strafe_goal.position.x += 1.0 * std::sin(yaw);
        strafe_goal.position.y -= 1.0 * std::cos(yaw);

        robot_sdk::MotionParams strafe_params = params;
        strafe_params.match_final_yaw = true;

        std::cout << "Strafing 1.0m right while holding heading...\n";
        res = ctrl.goTo(strafe_goal, strafe_params);
        std::cout << "Step 2 (strafe 1.0m right): " << robot_sdk::toString(res) << "\n";
        if (res != robot_sdk::MotionResult::Succeeded || transport->isShutdownRequested()) {
            return res == robot_sdk::MotionResult::Cancelled ? 0 : 1;
        }
    } else {
        if (robot->kinematics() == robot_sdk::KinematicsType::Ackermann) {
            std::cout << "Turn 90 deg right (Ackermann forward arc)...\n";
        }
        res = ctrl.turnAngle(-kPi / 2.0, params);
        std::cout << "Step 2 (turnAngle -90 deg): " << robot_sdk::toString(res) << "\n";
        if (res != robot_sdk::MotionResult::Succeeded || transport->isShutdownRequested()) {
            return res == robot_sdk::MotionResult::Cancelled ? 0 : 1;
        }

        res = ctrl.moveDistance(1.0, params);
        std::cout << "Step 3 (moveDistance 1.0m): " << robot_sdk::toString(res) << "\n";
        if (res != robot_sdk::MotionResult::Succeeded || transport->isShutdownRequested()) {
            return res == robot_sdk::MotionResult::Cancelled ? 0 : 1;
        }
    }

    // -------------------------------------------------------------------------
    // Part 2: Non-blocking *Async Mode B execution with main-thread work + Ctrl+C
    // -------------------------------------------------------------------------
    std::cout << "\n=== Part 2: Non-blocking moveDistanceAsync(0.5m) ===\n";
    std::future<robot_sdk::MotionResult> future = ctrl.moveDistanceAsync(0.5, params);

    while (ctrl.isBusy() || future.wait_for(std::chrono::milliseconds(100)) != std::future_status::ready) {
        if (transport->isShutdownRequested()) {
            std::cout << "Shutdown requested — cancelling async motion...\n";
            ctrl.cancel();
            break;
        }
    }

    const robot_sdk::MotionResult async_res = future.get();
    odom_printer.stop();
    std::cout << "Async motion finished with result: " << robot_sdk::toString(async_res) << "\n";
    return 0;
}
