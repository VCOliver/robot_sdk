/**
 * @file drive_and_grab_demo.cpp
 * @brief End-to-end mobile manipulation demo: drive LIMO from (0, 0) to (x, y),
 *        then move the myCobot 280 M5 arm to (arm_x, arm_y, arm_z) and grab.
 *
 * Demonstrates:
 *   1. Connecting to AgileX LIMO with ArmModule enabled by default.
 *   2. Validating Cartesian arm coordinates (box bounds + spherical reach)
 *      BEFORE moving the robot.
 *   3. Driving the mobile base in closed loop with MotionController::goTo().
 *   4. Sequencing the arm and adaptive gripper:
 *      open gripper -> ready pose -> above target -> grab target -> close gripper -> lift.
 *
 * Usage:
 *   ./drive_and_grab_demo [options]
 *     --base-x <m>    Base target X from start in meters      (default: 0.50)
 *     --base-y <m>    Base target Y from start in meters      (default: 0.00)
 *     --arm-x <mm>    Arm target X in arm frame, millimeters  (default: 150.0)
 *     --arm-y <mm>    Arm target Y in arm frame, millimeters  (default: 0.0)
 *     --arm-z <mm>    Arm target Z in arm frame, millimeters  (default: 180.0)
 *     --absolute      Treat (--base-x, --base-y) as absolute odom coordinates
 *     --sim           Gazebo mode (/odom + joint-space arm approximation)
 *     -h, --help      Show this help message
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

/**
 * @brief Sleep in 50 ms slices so Ctrl+C interrupts immediately.
 */
bool sleepInterruptible(
    const robot_sdk::ITransport& transport,
    std::chrono::milliseconds duration) {
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
        if (transport.isShutdownRequested()) {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    return !transport.isShutdownRequested();
}

/**
 * @brief Wait until the first odometry message arrives (or timeout).
 */
bool waitForOdometry(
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

void printUsage(const char* prog) {
    std::cout
        << "Usage: " << prog << " [options]\n"
        << "  --base-x <m>    Base target X from start in meters      (default: 0.50)\n"
        << "  --base-y <m>    Base target Y from start in meters      (default: 0.00)\n"
        << "  --arm-x <mm>    Arm target X in arm frame, millimeters  (default: 150.0)\n"
        << "  --arm-y <mm>    Arm target Y in arm frame, millimeters  (default: 0.0)\n"
        << "  --arm-z <mm>    Arm target Z in arm frame, millimeters  (default: 180.0)\n"
        << "  --absolute      Treat (--base-x, --base-y) as absolute odom coordinates\n"
        << "  --sim           Gazebo mode (/odom + joint-space arm approximation)\n"
        << "  -h, --help      Show this help message\n";
}

} // namespace

int main(int argc, char** argv) {
    using namespace std::chrono_literals;

    // -------------------------------------------------------------------------
    // 0. Parse command-line arguments (with safe defaults)
    // -------------------------------------------------------------------------
    double base_x_m = 0.50;
    double base_y_m = 0.00;
    double arm_x_mm = 150.0;
    double arm_y_mm = 0.0;
    double arm_z_mm = 180.0;
    bool absolute_odom = false;
    bool use_sim = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto needValue = [&](const std::string& flag, double& out) -> bool {
            if (i + 1 >= argc) {
                std::cerr << "Missing value after " << flag << "\n";
                return false;
            }
            out = std::stod(argv[++i]);
            return true;
        };

        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            return 0;
        } else if (arg == "--base-x") {
            if (!needValue(arg, base_x_m)) return 1;
        } else if (arg == "--base-y") {
            if (!needValue(arg, base_y_m)) return 1;
        } else if (arg == "--arm-x") {
            if (!needValue(arg, arm_x_mm)) return 1;
        } else if (arg == "--arm-y") {
            if (!needValue(arg, arm_y_mm)) return 1;
        } else if (arg == "--arm-z") {
            if (!needValue(arg, arm_z_mm)) return 1;
        } else if (arg == "--absolute") {
            absolute_odom = true;
        } else if (arg == "--sim") {
            use_sim = true;
        } else {
            std::cerr << "Unknown option: " << arg << "\n";
            printUsage(argv[0]);
            return 1;
        }
    }

    // -------------------------------------------------------------------------
    // 1. Create ROS 2 transport and LIMO robot (ArmModule is enabled by default)
    // -------------------------------------------------------------------------
    auto transport = std::make_shared<robot_sdk::Ros2Transport>("drive_and_grab_demo");

    robot_sdk::LimoConfig cfg;
    if (use_sim) {
        cfg.odom_topic = "/odom";
        cfg.arm_command_mode = robot_sdk::ArmCommandMode::PerJointScalar;
    }

    auto limo = robot_sdk::RobotFactory::createLimo(transport, cfg);
    robot_sdk::ArmModule* arm = limo->arm();
    if (!arm) {
        std::cerr << "Error: ArmModule is not attached.\n";
        return 1;
    }

    // -------------------------------------------------------------------------
    // 2. Define and pre-validate arm targets BEFORE moving the robot
    // -------------------------------------------------------------------------
    // Orientation (-180, 0, -90) points the gripper straight down toward the table/floor.
    constexpr double kApproachLiftMm = 50.0;
    const robot_sdk::ArmCoords grab_target{arm_x_mm, arm_y_mm, arm_z_mm, -180.0, 0.0, -90.0};
    const robot_sdk::ArmCoords above_target{
        arm_x_mm, arm_y_mm, arm_z_mm + kApproachLiftMm, -180.0, 0.0, -90.0};

    if (!use_sim) {
        if (auto err = arm->validateCoords(above_target)) {
            std::cerr << "Error: Approach pose is unreachable: " << *err << "\n";
            return 1;
        }
        if (auto err = arm->validateCoords(grab_target)) {
            std::cerr << "Error: Grab pose is unreachable: " << *err << "\n";
            return 1;
        }
    }

    // -------------------------------------------------------------------------
    // 3. Wait for initial odometry and compute base goal
    // -------------------------------------------------------------------------
    std::cout << "Waiting for odometry on " << cfg.odom_topic << "...\n";
    if (!waitForOdometry(*limo, *transport, 5000ms)) {
        std::cerr << "Error: No odometry received within 5 s. Is the robot/sim running?\n";
        return 1;
    }

    // Give /limo_status a short moment to auto-detect DiffDrive / Ackermann / Mecanum
    sleepInterruptible(*transport, 500ms);

    const auto start_pose = *limo->getPose();
    robot_sdk::Pose3D base_goal;
    if (absolute_odom) {
        base_goal = robot_sdk::Pose3D::from2D(base_x_m, base_y_m, 0.0);
    } else {
        // Transform local (base_x_m, base_y_m) from the robot's current pose into odom frame,
        // so "from 0 to (x, y)" always works even if the robot already moved earlier.
        const double yaw = start_pose.yaw();
        const double gx = start_pose.position.x + base_x_m * std::cos(yaw) - base_y_m * std::sin(yaw);
        const double gy = start_pose.position.y + base_x_m * std::sin(yaw) + base_y_m * std::cos(yaw);
        base_goal = robot_sdk::Pose3D::from2D(gx, gy, yaw);
    }

    std::cout << std::fixed << std::setprecision(2)
              << "\n[Step 1/4] Driving base (" << robot_sdk::toString(limo->kinematics()) << ")\n"
              << "  Start odom: (" << start_pose.position.x << ", " << start_pose.position.y << ") m\n"
              << "  Goal  odom: (" << base_goal.position.x << ", " << base_goal.position.y << ") m\n";

    robot_sdk::MotionController ctrl(*limo);
    robot_sdk::MotionParams params;
    params.linear_speed = 0.25;       // m/s
    params.angular_speed = 0.50;      // rad/s
    params.position_tolerance = 0.05; // stop within 5 cm of target
    params.match_final_yaw = false;   // only care about reaching (x, y)
    params.timeout_sec = 30.0;

    const auto motion_result = ctrl.goTo(base_goal, params);
    std::cout << "  Base result: " << robot_sdk::toString(motion_result) << "\n";
    if (motion_result != robot_sdk::MotionResult::Succeeded) {
        return motion_result == robot_sdk::MotionResult::Cancelled ? 0 : 1;
    }

    // -------------------------------------------------------------------------
    // 4. Arm & Gripper grab sequence
    // -------------------------------------------------------------------------
    std::cout << "\n[Step 2/4] Opening gripper and moving arm to ready pose...\n";
    arm->openGripper();
    if (!sleepInterruptible(*transport, 800ms)) return 0;

    // Bend elbow slightly so the arm leaves the straight-up singularity before Cartesian moves
    arm->setJointPositionsDeg({0.0, 0.0, -45.0, 45.0, 0.0, 0.0});
    if (!sleepInterruptible(*transport, 2500ms)) return 0;

    if (use_sim) {
        // Gazebo uses PerJointScalar (no IK service); demonstrate a joint-space reach & grab
        std::cout << "\n[Step 3/4] (Sim mode) Reaching forward in joint space and closing gripper...\n";
        arm->setJointPositionsDeg({0.0, 35.0, -70.0, 35.0, 0.0, 0.0});
        if (!sleepInterruptible(*transport, 2000ms)) return 0;

        arm->closeGripper();
        if (!sleepInterruptible(*transport, 1000ms)) return 0;

        std::cout << "\n[Step 4/4] (Sim mode) Lifting object back to ready pose...\n";
        arm->setJointPositionsDeg({0.0, 0.0, -45.0, 45.0, 0.0, 0.0});
        if (!sleepInterruptible(*transport, 2000ms)) return 0;
    } else {
        std::cout << std::fixed << std::setprecision(1)
                  << "\n[Step 3/4] Moving arm above (" << above_target.x << ", "
                  << above_target.y << ", " << above_target.z << ") mm...\n";
        if (!arm->setCoords(above_target, 30, robot_sdk::ArmMoveMode::Linear)) {
            std::cerr << "Error: Approach move failed: " << arm->lastError() << "\n";
            return 1;
        }
        if (!sleepInterruptible(*transport, 2500ms)) return 0;

        std::cout << "  Descending to grab (" << grab_target.x << ", "
                  << grab_target.y << ", " << grab_target.z << ") mm...\n";
        if (!arm->setCoords(grab_target, 20, robot_sdk::ArmMoveMode::Linear)) {
            std::cerr << "Error: Grab move failed: " << arm->lastError() << "\n";
            return 1;
        }
        if (!sleepInterruptible(*transport, 2500ms)) return 0;

        std::cout << "  Closing gripper to grab object...\n";
        arm->closeGripper();
        if (!sleepInterruptible(*transport, 1200ms)) return 0;

        std::cout << "\n[Step 4/4] Lifting object back up to (" << above_target.x << ", "
                  << above_target.y << ", " << above_target.z << ") mm...\n";
        if (!arm->setCoords(above_target, 25, robot_sdk::ArmMoveMode::Linear)) {
            std::cerr << "Warning: Lift move failed: " << arm->lastError() << "\n";
        }
        sleepInterruptible(*transport, 2500ms);
    }

    std::cout << "\nDrive-and-grab sequence complete! Holding pose cleanly.\n";
    return 0;
}
