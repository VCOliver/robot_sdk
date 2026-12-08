/**
 * @file arm_demo.cpp
 * @brief Gentle myCobot 280 M5 manipulator & gripper demo using robot_sdk (zero ROS 2 headers).
 *
 * Defaults to physical AgileX LIMO (`agx`) in ArmCommandMode::Service using
 * Cartesian coordinate control (`getCoords`/`setCoords`). Optional flags select
 * joint-space mode (`--joints`), legacy slider mode (`--slider`), or Gazebo
 * simulation (`--sim`). Holds the current arm position on exit or Ctrl+C.
 *
 * Usage:
 *   ./arm_demo [--coords] [--joints] [--sim] [--slider] [--help]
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
    std::cout << "Usage: " << prog << " [--coords] [--joints] [--sim] [--slider] [--help]\n"
              << "  (default)  Physical agx ArmCommandMode::Service in Cartesian coords mode\n"
              << "  --coords   Explicitly select Cartesian coordinates mode (default)\n"
              << "  --joints   Run joint-space demo instead (Joint 2 locked at 0 deg)\n"
              << "  --sim      Gazebo limo_ppe (ArmCommandMode::PerJointScalar, odom=/odom, joint-space)\n"
              << "  --slider   Physical agx legacy ArmCommandMode::JointState (joint-space)\n"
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

void printCoords(const std::string& label, const robot_sdk::ArmCoords& c) {
    std::cout << std::fixed << std::setprecision(1) << label
              << " (x=" << c.x << ", y=" << c.y << ", z=" << c.z
              << " mm | rx=" << c.rx << ", ry=" << c.ry << ", rz=" << c.rz << " deg)\n";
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

bool runGripperCycle(robot_sdk::ArmModule& arm, const robot_sdk::ITransport& transport) {
    arm.openGripper();
    std::cout << "  Gripper open (" << std::fixed << std::setprecision(2)
              << arm.targetGripperPosition() << " rad)\n";
    if (!sleepWithShutdownCheck(transport, std::chrono::milliseconds(1000))) {
        return false;
    }

    arm.closeGripper();
    std::cout << "  Gripper closed (" << arm.targetGripperPosition() << " rad)\n";
    if (!sleepWithShutdownCheck(transport, std::chrono::milliseconds(1000))) {
        return false;
    }

    arm.openGripper();
    std::cout << "  Gripper open (" << arm.targetGripperPosition() << " rad)\n";
    return sleepWithShutdownCheck(transport, std::chrono::milliseconds(800));
}

int runCoordsDemo(robot_sdk::ArmModule& arm, const robot_sdk::ITransport& transport) {
    constexpr int kGentleSpeed = 25;

    // 1. Move to upright home pose, then to a gentle non-singular working pose (J2 = 0 deg)
    //    well inside pymycobot's Z <= 412.67 mm and 280 mm reach envelope before Cartesian moves.
    std::cout << "[1/6] Moving to upright home pose {0, 0, 0, 0, 0, 0} deg...\n";
    arm.goHome();
    if (!sleepWithShutdownCheck(transport, std::chrono::milliseconds(2000))) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }

    std::cout << "[2/6] Moving to gentle working pose {0, 0, -45, 45, 0, 0} deg (J2 = 0)...\n";
    arm.setJointPositionsDeg({0.0, 0.0, -45.0, 45.0, 0.0, 0.0});
    if (!sleepWithShutdownCheck(transport, std::chrono::milliseconds(2000))) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }

    // 3. Query current end-effector Cartesian coordinates via GetCoords
    std::cout << "[3/6] Reading current Cartesian coordinates via /get_coords...\n";
    const auto start = arm.getCoords();
    if (!start.has_value()) {
        std::cerr << "Error: Could not read arm coordinates from /get_coords.\n"
                  << "Make sure the physical arm service driver is running on agx:\n"
                  << "  ros2 launch limo_base limo_all.launch.py\n";
        return 1;
    }
    printCoords("  Start:", *start);

    if (transport.isShutdownRequested()) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }

    // 4. Small, gentle Linear Cartesian offsets from start
    robot_sdk::ArmCoords target = *start;

    std::cout << "[4/6] Applying gentle Linear Cartesian offsets (speed=" << kGentleSpeed << ")...\n";
    target.x = start->x + 20.0;
    printCoords("  -> +20 mm X:", target);
    if (!arm.setCoords(target, kGentleSpeed, robot_sdk::ArmMoveMode::Linear)) {
        std::cerr << "  Warning: setCoords(+20 mm X) rejected/failed: " << arm.lastError() << "\n";
    }
    if (!sleepWithShutdownCheck(transport, std::chrono::milliseconds(1500))) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }

    target.z = start->z - 20.0;
    printCoords("  -> -20 mm Z:", target);
    if (!arm.setCoords(target, kGentleSpeed, robot_sdk::ArmMoveMode::Linear)) {
        std::cerr << "  Warning: setCoords(-20 mm Z) rejected/failed: " << arm.lastError() << "\n";
    }
    if (!sleepWithShutdownCheck(transport, std::chrono::milliseconds(1500))) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }

    target.x = start->x;
    printCoords("  -> Back to start X:", target);
    if (!arm.setCoords(target, kGentleSpeed, robot_sdk::ArmMoveMode::Linear)) {
        std::cerr << "  Warning: setCoords(back to start X) rejected/failed: " << arm.lastError() << "\n";
    }
    if (!sleepWithShutdownCheck(transport, std::chrono::milliseconds(1500))) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }

    // 5. Gentle gripper cycle
    std::cout << "[5/6] Testing gripper: open -> close -> open...\n";
    if (!runGripperCycle(arm, transport)) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }

    // 6. Return straight up via goHome()
    if (transport.isShutdownRequested()) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }
    std::cout << "[6/6] Returning straight up via goHome()...\n";
    arm.goHome();
    if (!sleepWithShutdownCheck(transport, std::chrono::milliseconds(1500))) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }

    std::cout << "Arm Cartesian demo complete — holding upright home position cleanly.\n";
    return 0;
}

int runJointsDemo(robot_sdk::ArmModule& arm, const robot_sdk::ITransport& transport) {
    // Safety limit: lock Joint 2 (index 1) at 0 deg so the arm never folds into the chassis
    arm.setJointLimitDeg(1, 0.0, 0.0);
    std::cout << "Safety: Joint 2 locked to [0.0, 0.0] deg.\n";

    const std::array<double, 6> kHomePoseDeg{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    // Joint 2 stays at 0.0 deg throughout the motion sequence
    const std::array<double, 6> kSafePoseDeg{20.0, 0.0, -20.0, 15.0, 0.0, 20.0};

    constexpr int kInterpSteps = 6;
    constexpr auto kStepDelay = std::chrono::milliseconds(250);

    // 1. Move to upright home pose
    std::cout << "[1/4] Moving to upright home pose {0, 0, 0, 0, 0, 0} deg...\n";
    arm.goHome();
    if (!sleepWithShutdownCheck(transport, std::chrono::milliseconds(1500))) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }

    // 2. Gently interpolate to a small safe pose
    std::cout << "[2/4] Moving smoothly to safe pose {20, 0, -20, 15, 0, 20} deg...\n";
    if (!moveSmoothlyDeg(arm, transport, kHomePoseDeg, kSafePoseDeg, kInterpSteps, kStepDelay) ||
        !sleepWithShutdownCheck(transport, std::chrono::milliseconds(1000))) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }

    // 3. Test adaptive gripper open -> close -> open
    std::cout << "[3/4] Testing gripper: open -> close -> open...\n";
    if (!runGripperCycle(arm, transport)) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }

    // 4. Smoothly return to upright home pose
    std::cout << "[4/4] Returning smoothly to upright home pose...\n";
    if (!moveSmoothlyDeg(arm, transport, arm.targetJointPositionsDeg(), kHomePoseDeg,
                         kInterpSteps, kStepDelay)) {
        std::cout << "\nInterrupted by signal — holding current arm position.\n";
        return 0;
    }
    arm.goHome();

    std::cout << "Arm joint-space demo complete — holding upright home position cleanly.\n";
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    bool use_sim = false;
    bool use_slider = false;
    bool use_joints = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--coords") {
            use_joints = false;
        } else if (arg == "--joints") {
            use_joints = true;
        } else if (arg == "--sim") {
            use_sim = true;
        } else if (arg == "--slider") {
            use_slider = true;
        } else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else {
            std::cerr << "Unknown option: " << arg << "\n";
            printUsage(argv[0]);
            return 1;
        }
    }

    if (use_sim && use_slider) {
        std::cerr << "Error: --sim and --slider cannot be combined.\n";
        return 1;
    }

    // Ros2Transport intercepts SIGINT/SIGTERM so we can exit cleanly without jerking the arm
    auto transport = std::make_shared<robot_sdk::Ros2Transport>("robot_sdk_arm_demo");

    robot_sdk::LimoConfig cfg;
    cfg.enable_arm = true;
    if (use_sim) {
        cfg.arm_command_mode = robot_sdk::ArmCommandMode::PerJointScalar;
        cfg.odom_topic = "/odom";
        use_joints = true;
    } else if (use_slider) {
        cfg.arm_command_mode = robot_sdk::ArmCommandMode::JointState;
        use_joints = true;
    } else {
        cfg.arm_command_mode = robot_sdk::ArmCommandMode::Service;
    }

    auto limo = robot_sdk::RobotFactory::createLimo(transport, cfg);
    robot_sdk::ArmModule* arm = limo->arm();
    if (!arm) {
        std::cerr << "Error: ArmModule was not attached to LimoRobot.\n";
        return 1;
    }

    const char* mode_label = "Physical agx Service (Cartesian coords)";
    if (use_sim) {
        mode_label = "Gazebo PerJointScalar (joint-space)";
    } else if (use_slider) {
        mode_label = "Physical agx JointState slider (joint-space)";
    } else if (use_joints) {
        mode_label = "Physical agx Service (joint-space)";
    }

    std::cout << "Connected myCobot 280 M5 arm (" << mode_label << ")\n"
              << "Waiting 500 ms for ROS 2 discovery...\n";

    if (!sleepWithShutdownCheck(*transport, std::chrono::milliseconds(500))) {
        std::cout << "Interrupted during startup — holding current arm position.\n";
        return 0;
    }

    return use_joints ? runJointsDemo(*arm, *transport) : runCoordsDemo(*arm, *transport);
}
