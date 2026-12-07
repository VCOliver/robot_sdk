/**
 * @file arm_demo.cpp
 * @brief Gentle myCobot 280 M5 manipulator & gripper demo using robot_sdk (zero ROS 2 headers).
 *
 * Demonstrates attaching ArmModule via LimoConfig, locking Joint 2 at 0 deg as a
 * safety limit to prevent chassis collisions, smoothly interpolating small steps
 * between poses, cycling the adaptive gripper, and holding position on Ctrl+C.
 *
 * Usage:
 *   ./arm_demo [--sim] [--help]
 */

#include <array>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include <robot_sdk/robot_sdk.hpp>

namespace {

void printUsage(const char* prog) {
    std::cout << "Usage: " << prog << " [--sim] [--help]\n"
              << "  (default)  Physical AgileX LIMO + myCobot 280 M5 "
                 "(ArmCommandMode::JointState on /joint_states)\n"
              << "  --sim      Gazebo limo_ppe simulation "
                 "(ArmCommandMode::PerJointScalar, odom=/odom)\n"
              << "  --help     Show this help message\n";
}

bool sleepWithShutdownCheck(
    const robot_sdk::ITransport& transport,
    std::chrono::milliseconds duration) {
    constexpr auto kTick = std::chrono::milliseconds(50);
    auto remaining = duration;
    while (remaining.count() > 0 && !transport.isShutdownRequested()) {
        const auto step = (remaining < kTick) ? remaining : kTick;
        std::this_thread::sleep_for(step);
        remaining -= step;
    }
    return !transport.isShutdownRequested();
}

void printJointsDeg(const std::string& label, const std::array<double, 6>& deg) {
    std::cout << std::fixed << std::setprecision(1) << label << " [";
    for (std::size_t i = 0; i < 6; ++i) {
        std::cout << (i > 0 ? ", " : "") << deg[i];
    }
    std::cout << "] deg\n";
}

bool moveSmoothlyDeg(
    robot_sdk::ArmModule& arm,
    const robot_sdk::ITransport& transport,
    const std::array<double, 6>& from_deg,
    const std::array<double, 6>& to_deg,
    int steps,
    std::chrono::milliseconds step_delay) {
    if (steps <= 1) {
        if (transport.isShutdownRequested()) {
            return false;
        }
        arm.setJointPositionsDeg(to_deg);
        return true;
    }

    for (int s = 1; s <= steps; ++s) {
        if (transport.isShutdownRequested()) {
            return false;
        }
        const double alpha = static_cast<double>(s) / static_cast<double>(steps);
        std::array<double, 6> interp{};
        for (std::size_t j = 0; j < 6; ++j) {
            interp[j] = from_deg[j] + alpha * (to_deg[j] - from_deg[j]);
        }
        arm.setJointPositionsDeg(interp);
        printJointsDeg("  step " + std::to_string(s) + "/" + std::to_string(steps) + ":",
                       arm.targetJointPositionsDeg());
        if (!sleepWithShutdownCheck(transport, step_delay)) {
            return false;
        }
    }
    return true;
}

} // namespace

int main(int argc, char** argv) {
    bool use_sim = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--sim") {
            use_sim = true;
        } else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else {
            std::cerr << "Unknown option: " << arg << "\n";
            printUsage(argv[0]);
            return 1;
        }
    }

    // Ros2Transport intercepts SIGINT/SIGTERM so we can exit cleanly without jerking the arm
    auto transport = std::make_shared<robot_sdk::Ros2Transport>("robot_sdk_arm_demo");

    robot_sdk::LimoConfig cfg;
    cfg.enable_arm = true;
    cfg.arm_command_mode = use_sim
        ? robot_sdk::ArmCommandMode::PerJointScalar
        : robot_sdk::ArmCommandMode::JointState;
    if (use_sim) {
        cfg.odom_topic = "/odom";
    }

    auto limo = robot_sdk::RobotFactory::createLimo(transport, cfg);
    robot_sdk::ArmModule* arm = limo->arm();
    if (!arm) {
        std::cerr << "Error: ArmModule was not attached to LimoRobot.\n";
        return 1;
    }

    // Safety limit: lock Joint 2 (index 1) at 0 deg so the arm never folds into the chassis
    arm->setJointLimitDeg(1, 0.0, 0.0);

    std::cout << "Connected myCobot 280 M5 arm ("
              << (use_sim ? "Gazebo PerJointScalar" : "Physical agx JointState") << ")\n"
              << "Safety: Joint 2 locked to [0.0, 0.0] deg.\n"
              << "Waiting 500 ms for DDS discovery...\n";

    if (!sleepWithShutdownCheck(*transport, std::chrono::milliseconds(500))) {
        std::cout << "Interrupted during startup — holding current arm position.\n";
        return 0;
    }

    const std::array<double, 6> kHomePoseDeg{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    // Joint 2 stays at 0.0 deg throughout the motion sequence
    const std::array<double, 6> kSafePoseDeg{20.0, 0.0, -20.0, 15.0, 0.0, 20.0};

    constexpr int kInterpSteps = 6;
    constexpr auto kStepDelay = std::chrono::milliseconds(250);

    // 1. Move to upright home pose
    std::cout << "[1/4] Moving to upright home pose {0, 0, 0, 0, 0, 0} deg...\n";
    arm->goHome();
    if (!sleepWithShutdownCheck(*transport, std::chrono::milliseconds(1500))) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }

    // 2. Gently interpolate to a small safe pose (max ~3.3 deg per 250 ms step)
    std::cout << "[2/4] Moving smoothly to safe pose {20, 0, -20, 15, 0, 20} deg...\n";
    if (!moveSmoothlyDeg(*arm, *transport, kHomePoseDeg, kSafePoseDeg, kInterpSteps, kStepDelay) ||
        !sleepWithShutdownCheck(*transport, std::chrono::milliseconds(1000))) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }

    // 3. Test adaptive gripper open -> close -> open
    std::cout << "[3/4] Testing gripper: open -> close -> open...\n";
    arm->openGripper();
    std::cout << "  Gripper open (" << std::fixed << std::setprecision(2)
              << arm->targetGripperPosition() << " rad)\n";
    if (!sleepWithShutdownCheck(*transport, std::chrono::milliseconds(1000))) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }

    arm->closeGripper();
    std::cout << "  Gripper closed (" << arm->targetGripperPosition() << " rad)\n";
    if (!sleepWithShutdownCheck(*transport, std::chrono::milliseconds(1000))) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }

    arm->openGripper();
    std::cout << "  Gripper open (" << arm->targetGripperPosition() << " rad)\n";
    if (!sleepWithShutdownCheck(*transport, std::chrono::milliseconds(800))) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }

    // 4. Smoothly return to upright home pose
    std::cout << "[4/4] Returning smoothly to upright home pose...\n";
    if (!moveSmoothlyDeg(*arm, *transport, arm->targetJointPositionsDeg(), kHomePoseDeg,
                         kInterpSteps, kStepDelay)) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }
    arm->goHome();

    std::cout << "Arm demo complete — holding upright home position cleanly.\n";
    return 0;
}
