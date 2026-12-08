/**
 * @file arm_teleop_demo.cpp
 * @brief Interactive keyboard teleoperation for the myCobot 280 M5 arm & gripper (zero ROS 2 headers).
 *
 * Defaults to physical AgileX LIMO (`agx`) in ArmCommandMode::Service starting in
 * Cartesian coordinate mode, with live toggling (`m`) between Cartesian Coords and
 * Joint angles, QWERTY and French AZERTY (`--fr`) layouts, legacy `--slider` mode,
 * and Gazebo `--sim` mode. Holds current arm position on exit or Ctrl+C.
 *
 * Usage:
 *   ./arm_teleop_demo [--joints] [--fr] [--sim] [--slider] [--lock-j2] [--help]
 */

#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include <robot_sdk/robot_sdk.hpp>

namespace {

/**
 * @brief RAII guard that configures stdin in non-canonical, no-echo mode and
 *        restores the original termios settings on destruction.
 */
class RawTerminalGuard {
public:
    RawTerminalGuard() {
        if (::isatty(STDIN_FILENO) != 1) {
            return;
        }
        if (::tcgetattr(STDIN_FILENO, &original_) != 0) {
            return;
        }
        active_ = true;
        termios raw = original_;
        raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        ::tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    }

    ~RawTerminalGuard() {
        if (active_) {
            ::tcsetattr(STDIN_FILENO, TCSANOW, &original_);
        }
    }

    RawTerminalGuard(const RawTerminalGuard&) = delete;
    RawTerminalGuard& operator=(const RawTerminalGuard&) = delete;

    bool isTty() const { return active_; }

private:
    termios original_{};
    bool active_ = false;
};

void printUsage(const char* prog) {
    std::cout << "Usage: " << prog
              << " [--joints] [--fr] [--sim] [--slider] [--lock-j2] [--help]\n"
              << "  (default)  Physical agx ArmCommandMode::Service, starts in Cartesian Coords mode\n"
              << "  --joints   Start in Joint-angle mode (live toggle 'm' still works in Service mode)\n"
              << "  --fr       Use French AZERTY key bindings\n"
              << "  --sim      Use Gazebo limo_ppe PerJointScalar arm topics (odom=/odom, joint mode)\n"
              << "  --slider   Use physical agx legacy JointState slider mode (joint mode)\n"
              << "  --lock-j2  Lock Joint 2 to 0.0 deg as a collision safety limit\n"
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

void printControls(
    bool is_fr,
    bool lock_j2,
    robot_sdk::ArmCommandMode cmd_mode,
    bool coords_mode) {
    const char* transport_label = "Physical agx Service";
    if (cmd_mode == robot_sdk::ArmCommandMode::PerJointScalar) {
        transport_label = "Gazebo PerJointScalar";
    } else if (cmd_mode == robot_sdk::ArmCommandMode::JointState) {
        transport_label = "Physical agx JointState (slider)";
    }

    std::cout << "\n=== robot_sdk myCobot 280 M5 Keyboard Teleop ===\n"
              << "Transport: " << transport_label
              << " | Active: " << (coords_mode ? "CARTESIAN COORDS" : "JOINT ANGLES")
              << (lock_j2 ? " | Joint 2 LOCKED (0 deg)" : "") << "\n";

    if (coords_mode) {
        if (is_fr) {
            std::cout << "Layout: AZERTY (--fr) — Cartesian Coords\n"
                      << "  z / s : X + / - (mm)\n"
                      << "  q / d : Y - / + (mm)\n"
                      << "  w / x : Z - / + (mm)\n";
        } else {
            std::cout << "Layout: QWERTY — Cartesian Coords\n"
                      << "  w / s : X + / - (mm)\n"
                      << "  a / d : Y - / + (mm)\n"
                      << "  z / x : Z - / + (mm)\n";
        }
        std::cout << "  u / j : Rx + / - (deg)\n"
                  << "  i / k : Ry + / - (deg)\n"
                  << "  o / l : Rz + / - (deg)\n"
                  << "  + / - : Linear step (2..25 mm) & angular step (1..20 deg); '=' increases\n";
    } else {
        if (is_fr) {
            std::cout << "Layout: AZERTY (--fr) — Joint Angles\n"
                      << "  q / d : Joint 1 - / +\n"
                      << "  z / s : Joint 2 + / -\n"
                      << "  w / x : Joint 3 - / +\n";
        } else {
            std::cout << "Layout: QWERTY — Joint Angles\n"
                      << "  a / d : Joint 1 - / +\n"
                      << "  w / s : Joint 2 + / -\n"
                      << "  z / x : Joint 3 - / +\n";
        }
        std::cout << "  u / j : Joint 4 + / -\n"
                  << "  i / k : Joint 5 + / -\n"
                  << "  o / l : Joint 6 + / -\n"
                  << "  + / - : Step size +/- (1..20 deg; '=' also increases)\n";
    }

    std::cout << "  g / h : Gripper open / close\n";
    if (cmd_mode == robot_sdk::ArmCommandMode::Service) {
        std::cout << "  m     : Toggle Coords <-> Joints mode\n";
    }
    std::cout << "  1     : Go to upright home pose {0, 0, 0, 0, 0, 0}\n"
              << "  2     : Go to saved pose (Joint default {0, 0, -30, 30, 0, 0}, or saved Coords)\n"
              << "  3     : Save current pose as pose 2\n"
              << "  " << (is_fr ? 'a' : 'q') << "     : Quit (holds current arm position)\n"
              << "  Ctrl+C: Quit (holds current arm position)\n\n";
}

void printCoordsStatus(
    const std::optional<robot_sdk::ArmCoords>& coords,
    const std::string& gripper_label,
    double gripper_rad,
    double linear_step_mm,
    double angular_step_deg) {
    std::cout << std::fixed << std::setprecision(1);
    if (coords.has_value()) {
        std::cout << "Coords=[x=" << coords->x << ", y=" << coords->y << ", z=" << coords->z
                  << " mm | rx=" << coords->rx << ", ry=" << coords->ry << ", rz=" << coords->rz
                  << " deg]";
    } else {
        std::cout << "Coords=[unavailable]";
    }
    std::cout << " | gripper=" << gripper_label << " (" << std::setprecision(2)
              << gripper_rad << " rad)"
              << std::setprecision(1)
              << " | step=" << linear_step_mm << " mm / " << angular_step_deg << " deg\n";
}

void printJointsStatus(
    const std::array<double, 6>& joints_deg,
    const std::string& gripper_label,
    double gripper_rad,
    double step_deg) {
    std::cout << std::fixed << std::setprecision(1)
              << "J=[" << joints_deg[0] << ", " << joints_deg[1] << ", " << joints_deg[2]
              << ", " << joints_deg[3] << ", " << joints_deg[4] << ", " << joints_deg[5] << "] deg"
              << " | gripper=" << gripper_label << " (" << std::setprecision(2)
              << gripper_rad << " rad)"
              << " | step=" << std::setprecision(1) << step_deg << " deg\n";
}

void warnCoordsUnavailable() {
    std::cerr << "Warning: Could not read current Cartesian coords via /get_coords.\n"
              << "  Make sure 'ros2 launch limo_base limo_all.launch.py' is running,\n"
              << "  or press '1' (home) or 'm' (switch to Joint-angle mode).\n";
}

} // namespace

int main(int argc, char** argv) {
    bool use_azerty = false;
    bool use_sim = false;
    bool use_slider = false;
    bool start_joints = false;
    bool lock_j2 = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--fr") {
            use_azerty = true;
        } else if (arg == "--sim") {
            use_sim = true;
        } else if (arg == "--slider") {
            use_slider = true;
        } else if (arg == "--joints") {
            start_joints = true;
        } else if (arg == "--lock-j2") {
            lock_j2 = true;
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

    auto transport = std::make_shared<robot_sdk::Ros2Transport>("robot_sdk_arm_teleop_demo");

    robot_sdk::LimoConfig cfg;
    cfg.enable_arm = true;
    if (use_sim) {
        cfg.arm_command_mode = robot_sdk::ArmCommandMode::PerJointScalar;
        cfg.odom_topic = "/odom";
        start_joints = true;
    } else if (use_slider) {
        cfg.arm_command_mode = robot_sdk::ArmCommandMode::JointState;
        start_joints = true;
    } else {
        cfg.arm_command_mode = robot_sdk::ArmCommandMode::Service;
    }

    auto limo = robot_sdk::RobotFactory::createLimo(transport, cfg);
    robot_sdk::ArmModule* arm = limo->arm();
    if (!arm) {
        std::cerr << "Error: ArmModule was not attached to LimoRobot.\n";
        return 1;
    }

    if (lock_j2) {
        arm->setJointLimitDeg(1, 0.0, 0.0);
    }

    std::cout << "Waiting 500 ms for ROS 2 discovery...\n";
    if (!sleepWithShutdownCheck(*transport, std::chrono::milliseconds(500))) {
        std::cout << "Interrupted during startup — holding current arm position.\n";
        return 0;
    }

    const robot_sdk::ArmCommandMode cmd_mode = arm->commandMode();
    bool coords_mode = (cmd_mode == robot_sdk::ArmCommandMode::Service) && !start_joints;

    constexpr int kTeleopSpeed = 30;
    double linear_step_mm = 10.0;
    double angular_step_deg = 5.0;
    double joint_step_deg = 5.0;
    std::string gripper_label = "neutral";

    std::optional<robot_sdk::ArmCoords> cur_coords;
    std::optional<robot_sdk::ArmCoords> saved_coords;
    std::array<double, 6> cur_joints_deg = arm->targetJointPositionsDeg();
    std::array<double, 6> saved_joints_deg{0.0, 0.0, -30.0, 30.0, 0.0, 0.0};

    printControls(use_azerty, lock_j2, cmd_mode, coords_mode);

    if (coords_mode) {
        cur_coords = arm->getCoords();
        if (!cur_coords.has_value()) {
            warnCoordsUnavailable();
        }
        printCoordsStatus(cur_coords, gripper_label, arm->targetGripperPosition(),
                          linear_step_mm, angular_step_deg);
    } else {
        if (auto live = arm->getJointPositionsDeg()) {
            cur_joints_deg = *live;
        }
        printJointsStatus(cur_joints_deg, gripper_label, arm->targetGripperPosition(),
                          joint_step_deg);
    }

    // RAII guard restores terminal settings on exit or Ctrl+C
    RawTerminalGuard term_guard;
    if (!term_guard.isTty()) {
        std::cerr << "Warning: stdin is not a TTY; keyboard input may not be interactive.\n";
    }

    while (!transport->isShutdownRequested()) {
        fd_set read_fds;
        FD_ZERO(&read_fds);
        FD_SET(STDIN_FILENO, &read_fds);

        timeval tv{};
        tv.tv_sec = 0;
        tv.tv_usec = 100000; // 100 ms poll timeout to remain responsive to Ctrl+C

        const int ready = ::select(STDIN_FILENO + 1, &read_fds, nullptr, nullptr, &tv);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }

        if (ready == 0 || !FD_ISSET(STDIN_FILENO, &read_fds)) {
            continue;
        }

        char ch = 0;
        const ssize_t n = ::read(STDIN_FILENO, &ch, 1);
        if (n <= 0 || ch == '\x03' || ch == '\x04') { // EOF / Ctrl+C / Ctrl+D
            break;
        }

        const char key = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        const char left_key = use_azerty ? 'q' : 'a';
        const char fwd_key = use_azerty ? 'z' : 'w';
        const char down_key = use_azerty ? 'w' : 'z';
        const char quit_key = use_azerty ? 'a' : 'q';

        if (key == quit_key) {
            break;
        }

        bool updated = true;

        if (key == 'm') {
            if (cmd_mode != robot_sdk::ArmCommandMode::Service) {
                std::cout << "Mode toggle 'm' is only available in Service mode.\n";
                updated = false;
            } else {
                coords_mode = !coords_mode;
                printControls(use_azerty, lock_j2, cmd_mode, coords_mode);
                if (coords_mode) {
                    cur_coords = arm->getCoords();
                    if (!cur_coords.has_value()) {
                        warnCoordsUnavailable();
                    }
                } else {
                    if (auto live = arm->getJointPositionsDeg()) {
                        cur_joints_deg = *live;
                    } else {
                        cur_joints_deg = arm->targetJointPositionsDeg();
                    }
                }
            }
        } else if (key == 'g') {
            arm->openGripper();
            gripper_label = "open";
        } else if (key == 'h') {
            arm->closeGripper();
            gripper_label = "closed";
        } else if (ch == '+' || ch == '=') {
            if (coords_mode) {
                linear_step_mm = std::min(25.0, linear_step_mm + 2.0);
                angular_step_deg = std::min(20.0, angular_step_deg + 1.0);
            } else {
                joint_step_deg = std::min(20.0, joint_step_deg + 1.0);
            }
        } else if (ch == '-') {
            if (coords_mode) {
                linear_step_mm = std::max(2.0, linear_step_mm - 2.0);
                angular_step_deg = std::max(1.0, angular_step_deg - 1.0);
            } else {
                joint_step_deg = std::max(1.0, joint_step_deg - 1.0);
            }
        } else if (ch == '1') {
            arm->goHome();
            if (coords_mode) {
                if (!sleepWithShutdownCheck(*transport, std::chrono::milliseconds(600))) {
                    break;
                }
                if (auto live = arm->getCoords()) {
                    cur_coords = *live;
                }
            } else {
                if (auto live = arm->getJointPositionsDeg()) {
                    cur_joints_deg = *live;
                } else {
                    cur_joints_deg = arm->targetJointPositionsDeg();
                }
            }
        } else if (ch == '2') {
            if (coords_mode) {
                if (!saved_coords.has_value()) {
                    std::cout << "No saved coord pose yet — press '3' first to save current coords.\n";
                    updated = false;
                } else {
                    if (arm->setCoords(*saved_coords, kTeleopSpeed, robot_sdk::ArmMoveMode::Linear)) {
                        cur_coords = *saved_coords;
                    } else {
                        std::cerr << "Warning: setCoords(saved pose) failed: "
                                  << arm->lastError() << "\n";
                        updated = false;
                    }
                }
            } else {
                arm->setJointPositionsDeg(saved_joints_deg);
                cur_joints_deg = arm->targetJointPositionsDeg();
            }
        } else if (ch == '3') {
            if (coords_mode) {
                if (!cur_coords.has_value()) {
                    cur_coords = arm->getCoords();
                }
                if (cur_coords.has_value()) {
                    saved_coords = *cur_coords;
                    std::cout << std::fixed << std::setprecision(1)
                              << "Saved coord pose 2: [x=" << saved_coords->x
                              << ", y=" << saved_coords->y << ", z=" << saved_coords->z
                              << " mm | rx=" << saved_coords->rx
                              << ", ry=" << saved_coords->ry
                              << ", rz=" << saved_coords->rz << " deg]\n";
                } else {
                    warnCoordsUnavailable();
                }
            } else {
                saved_joints_deg = cur_joints_deg;
                std::cout << std::fixed << std::setprecision(1)
                          << "Saved joint pose 2: [" << saved_joints_deg[0] << ", "
                          << saved_joints_deg[1] << ", " << saved_joints_deg[2] << ", "
                          << saved_joints_deg[3] << ", " << saved_joints_deg[4] << ", "
                          << saved_joints_deg[5] << "] deg\n";
            }
            updated = false;
        } else if (coords_mode) {
            bool is_coord_key = true;
            robot_sdk::ArmCoords delta{};
            if (key == fwd_key) {
                delta.x = linear_step_mm;
            } else if (key == 's') {
                delta.x = -linear_step_mm;
            } else if (key == left_key) {
                delta.y = -linear_step_mm;
            } else if (key == 'd') {
                delta.y = linear_step_mm;
            } else if (key == down_key) {
                delta.z = -linear_step_mm;
            } else if (key == 'x') {
                delta.z = linear_step_mm;
            } else if (key == 'u') {
                delta.rx = angular_step_deg;
            } else if (key == 'j') {
                delta.rx = -angular_step_deg;
            } else if (key == 'i') {
                delta.ry = angular_step_deg;
            } else if (key == 'k') {
                delta.ry = -angular_step_deg;
            } else if (key == 'o') {
                delta.rz = angular_step_deg;
            } else if (key == 'l') {
                delta.rz = -angular_step_deg;
            } else {
                is_coord_key = false;
                updated = false;
            }

            if (is_coord_key) {
                if (!cur_coords.has_value()) {
                    cur_coords = arm->getCoords();
                }
                if (!cur_coords.has_value()) {
                    warnCoordsUnavailable();
                    updated = false;
                } else {
                    robot_sdk::ArmCoords target = *cur_coords;
                    target.x += delta.x;
                    target.y += delta.y;
                    target.z += delta.z;
                    target.rx += delta.rx;
                    target.ry += delta.ry;
                    target.rz += delta.rz;
                    if (arm->setCoords(target, kTeleopSpeed, robot_sdk::ArmMoveMode::Linear)) {
                        cur_coords = target;
                    } else {
                        std::cerr << "Warning: setCoords failed: "
                                  << arm->lastError() << "\n";
                        updated = false;
                    }
                }
            }
        } else {
            bool is_joint_key = true;
            if (key == left_key) {
                cur_joints_deg[0] -= joint_step_deg;
            } else if (key == 'd') {
                cur_joints_deg[0] += joint_step_deg;
            } else if (key == fwd_key) {
                cur_joints_deg[1] += joint_step_deg;
            } else if (key == 's') {
                cur_joints_deg[1] -= joint_step_deg;
            } else if (key == down_key) {
                cur_joints_deg[2] -= joint_step_deg;
            } else if (key == 'x') {
                cur_joints_deg[2] += joint_step_deg;
            } else if (key == 'u') {
                cur_joints_deg[3] += joint_step_deg;
            } else if (key == 'j') {
                cur_joints_deg[3] -= joint_step_deg;
            } else if (key == 'i') {
                cur_joints_deg[4] += joint_step_deg;
            } else if (key == 'k') {
                cur_joints_deg[4] -= joint_step_deg;
            } else if (key == 'o') {
                cur_joints_deg[5] += joint_step_deg;
            } else if (key == 'l') {
                cur_joints_deg[5] -= joint_step_deg;
            } else {
                is_joint_key = false;
                updated = false;
            }

            if (is_joint_key) {
                arm->setJointPositionsDeg(cur_joints_deg);
                cur_joints_deg = arm->targetJointPositionsDeg();
            }
        }

        if (updated) {
            if (coords_mode) {
                printCoordsStatus(cur_coords, gripper_label, arm->targetGripperPosition(),
                                  linear_step_mm, angular_step_deg);
            } else {
                printJointsStatus(cur_joints_deg, gripper_label, arm->targetGripperPosition(),
                                  joint_step_deg);
            }
        }
    }

    // Never command an unexpected motion on exit: ArmModule holds its current position
    std::cout << "\nArm teleop stopped — holding current arm position.\n";
    return 0;
}
