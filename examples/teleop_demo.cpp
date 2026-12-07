/**
 * @file teleop_demo.cpp
 * @brief Interactive keyboard teleoperation demo with RAII raw terminal and select() loop.
 *
 * Supports AgileX LIMO (DiffDrive or Ackermann) and BlueROV2, with both QWERTY
 * (WASD + QE + RF) and French AZERTY (--fr: ZQSD + AE + RF) key layouts.
 *
 * Usage:
 *   ./teleop_demo [--bluerov2] [--sim] [--strafe] [--fr]
 */

#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

#include <cctype>
#include <cerrno>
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
    std::cout << "Usage: " << prog << " [--bluerov2] [--sim] [--strafe] [--fr]\n"
              << "  (default)   Control AgileX LIMO (auto-detects Ackermann/Diff/Mecanum from /limo_status)\n"
              << "  --bluerov2  Control BlueROV2 6-DOF underwater ROV\n"
              << "  --sim       Use Gazebo sim odometry (/odom) for LIMO\n"
              << "  --strafe    Require Mecanum / Holonomic3D strafing mode (errors if not active)\n"
              << "  --fr        Use French AZERTY bindings (ZQSD + AE + RF)\n";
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

void printControls(bool is_bluerov2, bool is_fr, robot_sdk::KinematicsType kinematics) {
    const bool can_strafe = (kinematics == robot_sdk::KinematicsType::Holonomic3D);
    std::cout << "\n=== robot_sdk Keyboard Teleop ===\n";
    if (is_fr) {
        std::cout << "Layout: AZERTY (--fr)\n"
                  << "  z / s : forward / backward\n"
                  << (can_strafe ? "  q / d : strafe left / right\n"
                                 : "  q / d : turn left / right\n")
                  << "  a / e : yaw left / right\n"
                  << (is_bluerov2 ? "  r / f : heave up / down\n"
                                  : "  r / f : increase / decrease speed\n");
    } else {
        std::cout << "Layout: QWERTY\n"
                  << "  w / s : forward / backward\n"
                  << (can_strafe ? "  a / d : strafe left / right\n"
                                 : "  a / d : turn left / right\n")
                  << "  q / e : yaw left / right\n"
                  << (is_bluerov2 ? "  r / f : heave up / down\n"
                                  : "  r / f : increase / decrease speed\n");
    }
    if (!is_bluerov2 && kinematics == robot_sdk::KinematicsType::Ackermann) {
        std::cout << "Mode: Ackermann (steering guarantees non-zero forward speed)\n";
    } else if (!is_bluerov2 && kinematics == robot_sdk::KinematicsType::Holonomic3D) {
        std::cout << "Mode: Mecanum (omnidirectional strafing enabled)\n";
    }
    std::cout << "  space / x : STOP\n"
              << "  Ctrl+C    : STOP & quit\n\n";
}

} // namespace

int main(int argc, char** argv) {
    bool use_bluerov2 = false;
    bool use_sim = false;
    bool require_strafe = false;
    bool use_azerty = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--limo") {
            use_bluerov2 = false;
        } else if (arg == "--bluerov2") {
            use_bluerov2 = true;
        } else if (arg == "--sim") {
            use_sim = true;
        } else if (arg == "--strafe") {
            require_strafe = true;
        } else if (arg == "--fr") {
            use_azerty = true;
        } else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else {
            std::cerr << "Unknown option: " << arg << "\n";
            printUsage(argv[0]);
            return 1;
        }
    }

    auto transport = std::make_shared<robot_sdk::Ros2Transport>("robot_sdk_teleop_demo");

    robot_sdk::LimoConfig limo_cfg;
    if (use_sim) {
        limo_cfg.odom_topic = "/odom";
    }

    std::unique_ptr<robot_sdk::IRobot> robot;
    if (use_bluerov2) {
        robot = robot_sdk::RobotFactory::createBlueRov2(transport);
    } else {
        auto limo = robot_sdk::RobotFactory::createLimo(transport, limo_cfg);
        waitForLimoKinematics(*limo, *transport, std::chrono::milliseconds(800));
        if (limo->hasDetectedKinematics()) {
            std::cout << "Detected kinematics from /limo_status: "
                      << robot_sdk::toString(limo->kinematics()) << "\n";
        }
        robot = std::move(limo);
    }

    if (require_strafe && robot->kinematics() != robot_sdk::KinematicsType::Holonomic3D) {
        std::cerr << "Error: --strafe requires Mecanum (Holonomic3D) mode, but current kinematics is "
                  << robot_sdk::toString(robot->kinematics()) << ".\n"
                  << "On AgileX LIMO, mount Mecanum wheels and launch limo_base with use_mcnamu:=true.\n";
        return 1;
    }

    printControls(use_bluerov2, use_azerty, robot->kinematics());

    // RAII guard ensures terminal settings are restored on exit or Ctrl+C
    RawTerminalGuard term_guard;
    if (!term_guard.isTty()) {
        std::cerr << "Warning: stdin is not a TTY; keyboard input may not be interactive.\n";
    }

    double lin_speed = use_bluerov2 ? 0.50 : 0.25;
    double ang_speed = 0.60;
    robot_sdk::Twist cmd;
    int print_divider = 0;

    while (!transport->isShutdownRequested()) {
        fd_set read_fds;
        FD_ZERO(&read_fds);
        FD_SET(STDIN_FILENO, &read_fds);

        timeval tv{};
        tv.tv_sec = 0;
        tv.tv_usec = 100000; // 100 ms loop (10 Hz)

        const int ready = ::select(STDIN_FILENO + 1, &read_fds, nullptr, nullptr, &tv);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }

        if (ready > 0 && FD_ISSET(STDIN_FILENO, &read_fds)) {
            char ch = 0;
            const ssize_t n = ::read(STDIN_FILENO, &ch, 1);
            if (n <= 0) {
                break;
            }
            if (ch == '\x03' || ch == '\x04') { // Ctrl+C / Ctrl+D
                break;
            }

            const char key = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            const char fwd_key = use_azerty ? 'z' : 'w';
            const char left_key = use_azerty ? 'q' : 'a';
            const char yaw_left_key = use_azerty ? 'a' : 'q';

            if (key == fwd_key) {
                cmd = robot_sdk::Twist{};
                cmd.linear.x = lin_speed;
            } else if (key == 's') {
                cmd = robot_sdk::Twist{};
                cmd.linear.x = -lin_speed;
            } else if (key == left_key) {
                if (robot->kinematics() == robot_sdk::KinematicsType::Holonomic3D) {
                    cmd = robot_sdk::Twist{};
                    cmd.linear.y = lin_speed;
                } else {
                    cmd.linear.y = 0.0;
                    cmd.linear.z = 0.0;
                    cmd.angular.z = ang_speed;
                }
            } else if (key == 'd') {
                if (robot->kinematics() == robot_sdk::KinematicsType::Holonomic3D) {
                    cmd = robot_sdk::Twist{};
                    cmd.linear.y = -lin_speed;
                } else {
                    cmd.linear.y = 0.0;
                    cmd.linear.z = 0.0;
                    cmd.angular.z = -ang_speed;
                }
            } else if (key == yaw_left_key) {
                cmd.linear.y = 0.0;
                cmd.linear.z = 0.0;
                cmd.angular.z = ang_speed;
            } else if (key == 'e') {
                cmd.linear.y = 0.0;
                cmd.linear.z = 0.0;
                cmd.angular.z = -ang_speed;
            } else if (key == 'r') {
                if (use_bluerov2) {
                    cmd = robot_sdk::Twist{};
                    cmd.linear.z = lin_speed;
                } else {
                    lin_speed = std::min(0.50, lin_speed + 0.05);
                    if (cmd.linear.x > 0.0) {
                        cmd.linear.x = lin_speed;
                    } else if (cmd.linear.x < 0.0) {
                        cmd.linear.x = -lin_speed;
                    }
                }
            } else if (key == 'f') {
                if (use_bluerov2) {
                    cmd = robot_sdk::Twist{};
                    cmd.linear.z = -lin_speed;
                } else {
                    lin_speed = std::max(0.05, lin_speed - 0.05);
                    if (cmd.linear.x > 0.0) {
                        cmd.linear.x = lin_speed;
                    } else if (cmd.linear.x < 0.0) {
                        cmd.linear.x = -lin_speed;
                    }
                }
            } else if (key == ' ' || key == 'x') {
                cmd = robot_sdk::Twist{};
                robot->stop();
            }

            if (!use_bluerov2 &&
                robot->kinematics() == robot_sdk::KinematicsType::Ackermann &&
                std::abs(cmd.angular.z) > 1e-4 &&
                std::abs(cmd.linear.x) < limo_cfg.min_ackermann_linear_speed) {
                cmd.linear.x = (cmd.linear.x < 0.0)
                                   ? -limo_cfg.min_ackermann_linear_speed
                                   : limo_cfg.min_ackermann_linear_speed;
            }
        }

        robot->setVelocity(cmd);

        if (++print_divider >= 5) { // Print live odometry every ~500 ms
            print_divider = 0;
            std::cout << std::fixed << std::setprecision(2)
                      << "cmd=(" << cmd.linear.x << ", " << cmd.linear.y
                      << ", " << cmd.linear.z << ", wz=" << cmd.angular.z << ") | ";
            if (const auto odom = robot->getOdometry()) {
                std::cout << "odom=(" << odom->pose.position.x << ", "
                          << odom->pose.position.y << ", "
                          << odom->pose.position.z << ") yaw="
                          << odom->pose.yaw() << " rad\n";
            } else {
                std::cout << "odom=(waiting...)\n";
            }
        }
    }

    robot->stop();
    std::cout << "\nTeleop stopped cleanly.\n";
    return 0;
}
