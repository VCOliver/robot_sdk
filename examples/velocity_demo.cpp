/**
 * @file velocity_demo.cpp
 * @brief Mode A direct velocity control example using robot_sdk (zero ROS 2 headers).
 *
 * Demonstrates open-loop velocity streaming at 10 Hz with live odometry and
 * LiDAR/sonar obstacle distance feedback, plus clean Ctrl+C / exit stopping.
 *
 * Usage:
 *   ./velocity_demo [--bluerov2] [--sim] [--strafe]
 */

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include <robot_sdk/robot_sdk.hpp>

namespace {

void printUsage(const char* prog) {
    std::cout << "Usage: " << prog << " [--bluerov2] [--sim] [--strafe]\n"
              << "  (default)   Control an AgileX LIMO (odom=/wheel/odom, auto-detects mode from /limo_status)\n"
              << "  --bluerov2  Control a BlueROV2 underwater vehicle\n"
              << "  --sim       Use Gazebo sim odometry (/odom) for LIMO\n"
              << "  --strafe    Strafe sideways (requires Mecanum / Holonomic3D mode; errors otherwise)\n";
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

    // Create the ROS 2 transport (intercepts SIGINT/SIGTERM for safe stop before DDS teardown)
    auto transport = std::make_shared<robot_sdk::Ros2Transport>("robot_sdk_velocity_demo");

    std::unique_ptr<robot_sdk::IRobot> robot;
    if (use_bluerov2) {
        robot = robot_sdk::RobotFactory::createBlueRov2(transport);
    } else {
        robot_sdk::LimoConfig cfg;
        if (use_sim) {
            cfg.odom_topic = "/odom";
        }
        auto limo = robot_sdk::RobotFactory::createLimo(transport, cfg);
        waitForLimoKinematics(*limo, *transport, std::chrono::milliseconds(800));
        if (limo->hasDetectedKinematics()) {
            std::cout << "Detected kinematics from /limo_status: "
                      << robot_sdk::toString(limo->kinematics()) << "\n";
        }
        robot = std::move(limo);
    }

    std::cout << "Connected robot: " << robot->name()
              << " (kinematics: " << robot_sdk::toString(robot->kinematics()) << ")\n";

    if (use_strafe && robot->kinematics() != robot_sdk::KinematicsType::Holonomic3D) {
        std::cerr << "Error: --strafe requires Mecanum (Holonomic3D) mode, but current kinematics is "
                  << robot_sdk::toString(robot->kinematics()) << ".\n"
                  << "On AgileX LIMO, mount Mecanum wheels and launch limo_base with use_mcnamu:=true.\n";
        return 1;
    }

    robot_sdk::Twist cmd;
    if (use_strafe) {
        std::cout << "Streaming sideways strafe velocity (linear.y = -0.20 m/s, right) at 10 Hz for 2.0 s. Press Ctrl+C to abort.\n";
        cmd.linear.y = -0.20;
    } else {
        std::cout << "Streaming forward velocity (0.20 m/s) at 10 Hz for 2.0 s. Press Ctrl+C to abort.\n";
        cmd.linear.x = 0.20;
    }

    constexpr int kTotalTicks = 20; // 2.0 s at 10 Hz
    for (int tick = 0; tick < kTotalTicks && !transport->isShutdownRequested(); ++tick) {
        robot->setVelocity(cmd);

        std::cout << std::fixed << std::setprecision(2)
                  << "[" << std::setw(2) << (tick + 1) << "/" << kTotalTicks << "] ";

        if (const auto odom = robot->getOdometry()) {
            std::cout << "odom=("
                      << odom->pose.position.x << ", "
                      << odom->pose.position.y << ", "
                      << odom->pose.position.z << ") yaw="
                      << odom->pose.yaw() << " rad";
        } else {
            std::cout << "odom=(waiting...)";
        }

        if (const auto* lidar = robot->lidar()) {
            if (const auto scan = lidar->latest()) {
                const float min_r = scan->minRange();
                if (std::isfinite(min_r)) {
                    std::cout << " | min_range=" << min_r << " m";
                } else {
                    std::cout << " | min_range=inf";
                }
            }
        }
        std::cout << "\n";

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    // Explicitly stop before exiting (RAII ~IRobot also guarantees stop())
    robot->stop();
    std::cout << (transport->isShutdownRequested()
                      ? "Interrupted by signal — robot stopped safely.\n"
                      : "Demo complete — robot stopped safely.\n");
    return 0;
}
