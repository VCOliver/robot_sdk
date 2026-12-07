/**
 * @file arm_teleop_demo.cpp
 * @brief Interactive keyboard teleoperation for the myCobot 280 M5 arm & gripper (zero ROS 2 headers).
 *
 * Uses an RAII raw terminal guard and select() loop modeled on teleop_demo.cpp,
 * with key bindings matching mycobot_280's teleop_keyboard.py for both QWERTY
 * and French AZERTY (--fr) keyboards. Exits cleanly while holding the current
 * arm position.
 *
 * Usage:
 *   ./arm_teleop_demo [--fr] [--sim] [--lock-j2] [--help]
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
    std::cout << "Usage: " << prog << " [--fr] [--sim] [--lock-j2] [--help]\n"
              << "  --fr       Use French AZERTY key bindings\n"
              << "  --sim      Use Gazebo limo_ppe PerJointScalar arm topics (odom=/odom)\n"
              << "  --lock-j2  Lock Joint 2 to 0.0 deg as a collision safety limit\n"
              << "  --help     Show this help message\n";
}

void printControls(bool is_fr, bool lock_j2, bool use_sim) {
    std::cout << "\n=== robot_sdk myCobot 280 M5 Keyboard Teleop ===\n"
              << "Mode: " << (use_sim ? "Gazebo PerJointScalar" : "Physical agx JointState")
              << (lock_j2 ? " | Joint 2 LOCKED (0 deg)" : "") << "\n";
    if (is_fr) {
        std::cout << "Layout: AZERTY (--fr)\n"
                  << "  q / d : Joint 1 - / +\n"
                  << "  z / s : Joint 2 + / -\n"
                  << "  w / x : Joint 3 - / +\n"
                  << "  u / j : Joint 4 + / -\n"
                  << "  i / k : Joint 5 + / -\n"
                  << "  o / l : Joint 6 + / -\n"
                  << "  g / h : Gripper open / close\n"
                  << "  + / - : Step size +/- (1..20 deg; '=' also increases)\n"
                  << "  1     : Go to upright init pose {0, 0, 0, 0, 0, 0}\n"
                  << "  2     : Go to saved pose (default {0, 0, -30, 30, 0, 0})\n"
                  << "  3     : Save current target angles as pose 2\n"
                  << "  a     : Quit (holds current arm position)\n";
    } else {
        std::cout << "Layout: QWERTY\n"
                  << "  a / d : Joint 1 - / +\n"
                  << "  w / s : Joint 2 + / -\n"
                  << "  z / x : Joint 3 - / +\n"
                  << "  u / j : Joint 4 + / -\n"
                  << "  i / k : Joint 5 + / -\n"
                  << "  o / l : Joint 6 + / -\n"
                  << "  g / h : Gripper open / close\n"
                  << "  + / - : Step size +/- (1..20 deg; '=' also increases)\n"
                  << "  1     : Go to upright init pose {0, 0, 0, 0, 0, 0}\n"
                  << "  2     : Go to saved pose (default {0, 0, -30, 30, 0, 0})\n"
                  << "  3     : Save current target angles as pose 2\n"
                  << "  q     : Quit (holds current arm position)\n";
    }
    std::cout << "  Ctrl+C: Quit (holds current arm position)\n\n";
}

void printArmStatus(
    const robot_sdk::ArmModule& arm,
    const std::string& gripper_label,
    double step_deg) {
    const auto joints = arm.targetJointPositionsDeg();
    std::cout << std::fixed << std::setprecision(1)
              << "J=[" << joints[0] << ", " << joints[1] << ", " << joints[2]
              << ", " << joints[3] << ", " << joints[4] << ", " << joints[5] << "] deg"
              << " | gripper=" << gripper_label << " (" << std::setprecision(2)
              << arm.targetGripperPosition() << " rad)"
              << " | step=" << std::setprecision(1) << step_deg << " deg\n";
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

} // namespace

int main(int argc, char** argv) {
    bool use_azerty = false;
    bool use_sim = false;
    bool lock_j2 = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--fr") {
            use_azerty = true;
        } else if (arg == "--sim") {
            use_sim = true;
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

    auto transport = std::make_shared<robot_sdk::Ros2Transport>("robot_sdk_arm_teleop_demo");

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

    if (lock_j2) {
        arm->setJointLimitDeg(1, 0.0, 0.0);
    }

    std::cout << "Waiting 500 ms for DDS discovery...\n";
    if (!sleepWithShutdownCheck(*transport, std::chrono::milliseconds(500))) {
        std::cout << "Interrupted during startup — holding current arm position.\n";
        return 0;
    }

    printControls(use_azerty, lock_j2, use_sim);

    // RAII guard restores terminal settings on exit or Ctrl+C
    RawTerminalGuard term_guard;
    if (!term_guard.isTty()) {
        std::cerr << "Warning: stdin is not a TTY; keyboard input may not be interactive.\n";
    }

    double step_deg = 5.0;
    std::string gripper_label = "neutral";
    std::array<double, 6> saved_pose_deg{0.0, 0.0, -30.0, 30.0, 0.0, 0.0};

    printArmStatus(*arm, gripper_label, step_deg);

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
        const char j1_neg_key = use_azerty ? 'q' : 'a';
        const char j2_pos_key = use_azerty ? 'z' : 'w';
        const char j3_neg_key = use_azerty ? 'w' : 'z';
        const char quit_key = use_azerty ? 'a' : 'q';

        if (key == quit_key) {
            break;
        }

        const auto cur_deg = arm->targetJointPositionsDeg();
        bool updated = true;

        if (key == j1_neg_key) {
            arm->setJointPositionDeg(0, cur_deg[0] - step_deg);
        } else if (key == 'd') {
            arm->setJointPositionDeg(0, cur_deg[0] + step_deg);
        } else if (key == j2_pos_key) {
            arm->setJointPositionDeg(1, cur_deg[1] + step_deg);
        } else if (key == 's') {
            arm->setJointPositionDeg(1, cur_deg[1] - step_deg);
        } else if (key == j3_neg_key) {
            arm->setJointPositionDeg(2, cur_deg[2] - step_deg);
        } else if (key == 'x') {
            arm->setJointPositionDeg(2, cur_deg[2] + step_deg);
        } else if (key == 'u') {
            arm->setJointPositionDeg(3, cur_deg[3] + step_deg);
        } else if (key == 'j') {
            arm->setJointPositionDeg(3, cur_deg[3] - step_deg);
        } else if (key == 'i') {
            arm->setJointPositionDeg(4, cur_deg[4] + step_deg);
        } else if (key == 'k') {
            arm->setJointPositionDeg(4, cur_deg[4] - step_deg);
        } else if (key == 'o') {
            arm->setJointPositionDeg(5, cur_deg[5] + step_deg);
        } else if (key == 'l') {
            arm->setJointPositionDeg(5, cur_deg[5] - step_deg);
        } else if (key == 'g') {
            arm->openGripper();
            gripper_label = "open";
        } else if (key == 'h') {
            arm->closeGripper();
            gripper_label = "closed";
        } else if (ch == '+' || ch == '=') {
            step_deg = std::min(20.0, step_deg + 1.0);
        } else if (ch == '-') {
            step_deg = std::max(1.0, step_deg - 1.0);
        } else if (ch == '1') {
            arm->goHome();
        } else if (ch == '2') {
            arm->setJointPositionsDeg(saved_pose_deg);
        } else if (ch == '3') {
            saved_pose_deg = cur_deg;
            std::cout << std::fixed << std::setprecision(1)
                      << "Saved pose 2: [" << saved_pose_deg[0] << ", " << saved_pose_deg[1]
                      << ", " << saved_pose_deg[2] << ", " << saved_pose_deg[3]
                      << ", " << saved_pose_deg[4] << ", " << saved_pose_deg[5] << "] deg\n";
            updated = false;
        } else {
            updated = false;
        }

        if (updated) {
            printArmStatus(*arm, gripper_label, step_deg);
        }
    }

    // Never command an unexpected motion on exit: ArmModule holds its current position
    std::cout << "\nArm teleop stopped — holding current arm position.\n";
    return 0;
}
