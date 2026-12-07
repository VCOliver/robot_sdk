/**
 * @file test_motion_controller.cpp
 * @brief Unit tests for IMotionStrategy implementations and MotionController.
 */

#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>

#include <robot_sdk/robot_sdk.hpp>

namespace {

constexpr double kPi = 3.14159265358979323846;

int g_checks_run = 0;
int g_checks_failed = 0;

#define CHECK(cond)                                                                     \
    do {                                                                                \
        ++g_checks_run;                                                                 \
        if (!(cond)) {                                                                  \
            ++g_checks_failed;                                                          \
            std::cerr << "  [FAIL] " << __FILE__ << ":" << __LINE__                     \
                      << " CHECK(" << #cond << ")\n";                                   \
        }                                                                               \
    } while (false)

#define CHECK_NEAR(actual, expected, tol)                                               \
    do {                                                                                \
        ++g_checks_run;                                                                 \
        const double _a = static_cast<double>(actual);                                  \
        const double _e = static_cast<double>(expected);                                \
        const double _t = static_cast<double>(tol);                                     \
        if (!std::isfinite(_a) || std::abs(_a - _e) > _t) {                             \
            ++g_checks_failed;                                                          \
            std::cerr << "  [FAIL] " << __FILE__ << ":" << __LINE__                     \
                      << " CHECK_NEAR(" << #actual << "=" << _a << ", "                 \
                      << #expected << "=" << _e << ", tol=" << _t << ")\n";             \
        }                                                                               \
    } while (false)

/**
 * @brief Lightweight background kinematic simulator integrating /cmd_vel into odometry.
 */
class MockSimLoop {
public:
    MockSimLoop(
        std::shared_ptr<robot_sdk::MockTransport> transport,
        std::string cmd_topic,
        std::string odom_topic,
        robot_sdk::Pose3D initial_pose = {},
        bool ackermann_physics = false,
        double lateral_drift_ratio = 0.0)
        : transport_(std::move(transport)),
          cmd_topic_(std::move(cmd_topic)),
          odom_topic_(std::move(odom_topic)),
          x_(initial_pose.position.x),
          y_(initial_pose.position.y),
          z_(initial_pose.position.z),
          yaw_(initial_pose.yaw()),
          ackermann_physics_(ackermann_physics),
          lateral_drift_ratio_(lateral_drift_ratio) {
        publishCurrentOdom(robot_sdk::Twist{});
        thread_ = std::thread([this]() { run(); });
    }

    ~MockSimLoop() {
        stop();
    }

    void stop() {
        running_.store(false);
        if (thread_.joinable()) {
            thread_.join();
        }
    }

private:
    void publishCurrentOdom(const robot_sdk::Twist& tw) {
        robot_sdk::Odometry odom;
        odom.frame_id = "odom";
        odom.child_frame_id = "base_link";
        odom.pose.position = {x_, y_, z_};
        odom.pose.orientation = robot_sdk::Quaternion::fromYaw(yaw_);
        odom.twist = tw;
        transport_->injectOdometry(odom_topic_, odom);
    }

    void run() {
        constexpr double dt = 0.01; // 100 Hz physics step
        while (running_.load()) {
            const auto cmd = transport_->lastTwist(cmd_topic_).value_or(robot_sdk::Twist{});
            // In Ackermann mode (matching physical limo_base), yaw cannot change when vx == 0.
            if (!ackermann_physics_ || std::abs(cmd.linear.x) > 1e-6) {
                yaw_ += cmd.angular.z * dt;
            }
            x_ += (cmd.linear.x * std::cos(yaw_) - cmd.linear.y * std::sin(yaw_)) * dt;
            y_ += (cmd.linear.x * std::sin(yaw_) + cmd.linear.y * std::cos(yaw_)) * dt;
            if (lateral_drift_ratio_ != 0.0 && std::abs(cmd.linear.x) > 1e-6) {
                // Inject unmodeled lateral floor drift perpendicular to initial +X heading.
                y_ += lateral_drift_ratio_ * std::abs(cmd.linear.x) * dt;
            }
            z_ += cmd.linear.z * dt;
            publishCurrentOdom(cmd);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }

    std::shared_ptr<robot_sdk::MockTransport> transport_;
    std::string cmd_topic_;
    std::string odom_topic_;
    double x_ = 0.0;
    double y_ = 0.0;
    double z_ = 0.0;
    double yaw_ = 0.0;
    bool ackermann_physics_ = false;
    double lateral_drift_ratio_ = 0.0;
    std::atomic<bool> running_{true};
    std::thread thread_;
};

void testDiffDriveStrategy() {
    std::cout << "[TEST] testDiffDriveStrategy\n";
    robot_sdk::DiffDriveStrategy strat;
    CHECK(strat.name() == "DiffDrive");

    robot_sdk::MotionParams params;
    params.linear_speed = 0.4;
    params.angular_speed = 1.0;
    params.position_tolerance = 0.05;
    params.yaw_tolerance = 0.05;

    // Goal straight ahead
    const auto origin = robot_sdk::Pose3D::from2D(0.0, 0.0, 0.0);
    const auto ahead = robot_sdk::Pose3D::from2D(2.0, 0.0, 0.0);
    CHECK(!strat.isGoalReached(origin, ahead, params));
    const auto cmd_fwd = strat.computeVelocity(origin, ahead, params);
    CHECK(cmd_fwd.linear.x > 0.0);
    CHECK_NEAR(cmd_fwd.angular.z, 0.0, 1e-6);

    // Goal to the left (+90 deg): should rotate positively (+wz)
    const auto left = robot_sdk::Pose3D::from2D(0.0, 2.0, kPi / 2.0);
    const auto cmd_turn = strat.computeVelocity(origin, left, params);
    CHECK(cmd_turn.angular.z > 0.0);

    // Reached within tolerances
    const auto near_goal = robot_sdk::Pose3D::from2D(1.98, 0.01, 0.02);
    CHECK(strat.isGoalReached(near_goal, ahead, params));
}

void testAckermannStrategy() {
    std::cout << "[TEST] testAckermannStrategy\n";
    robot_sdk::AckermannStrategy strat;
    CHECK(strat.name() == "Ackermann");

    robot_sdk::MotionParams params;
    params.linear_speed = 0.4;
    params.angular_speed = 1.0;
    params.min_ackermann_linear_speed = 0.20;
    params.position_tolerance = 0.05;
    params.yaw_tolerance = 0.05;

    // Turning toward off-axis goal MUST maintain non-zero linear velocity (vx != 0)
    const auto origin = robot_sdk::Pose3D::from2D(0.0, 0.0, 0.0);
    const auto diag_goal = robot_sdk::Pose3D::from2D(2.0, 2.0, 0.5);
    const auto cmd_diag = strat.computeVelocity(origin, diag_goal, params);
    CHECK(std::abs(cmd_diag.angular.z) > 1e-4);
    CHECK(std::abs(cmd_diag.linear.x) >= params.min_ackermann_linear_speed - 1e-6);

    // Sharp 90-deg off-axis goal also cannot spin in place with vx == 0
    const auto side_goal = robot_sdk::Pose3D::from2D(0.0, 2.0, kPi / 2.0);
    const auto cmd_side = strat.computeVelocity(origin, side_goal, params);
    CHECK(std::abs(cmd_side.angular.z) > 1e-4);
    CHECK(std::abs(cmd_side.linear.x) >= params.min_ackermann_linear_speed - 1e-6);

    // Final yaw alignment (dist == 0, match_final_yaw == true) commands +min_ack even if linear_speed == 0
    robot_sdk::MotionParams turn_params = params;
    turn_params.linear_speed = 0.0;
    turn_params.match_final_yaw = true;
    const auto turn_goal = robot_sdk::Pose3D::from2D(0.0, 0.0, -kPi / 2.0);
    const auto cmd_yaw = strat.computeVelocity(origin, turn_goal, turn_params);
    CHECK(cmd_yaw.angular.z < -1e-4);
    CHECK_NEAR(cmd_yaw.linear.x, turn_params.min_ackermann_linear_speed, 1e-6);

    // Reverse deadband: slightly negative dx_body (-0.03) still drives forward; -0.20 reverses
    const auto slightly_behind = robot_sdk::Pose3D::from2D(-0.03, 1.0, 0.0);
    const auto cmd_deadband = strat.computeVelocity(origin, slightly_behind, params);
    CHECK(cmd_deadband.linear.x >= params.min_ackermann_linear_speed - 1e-6);

    const auto clearly_behind = robot_sdk::Pose3D::from2D(-0.20, 1.0, 0.0);
    const auto cmd_rev = strat.computeVelocity(origin, clearly_behind, params);
    CHECK(cmd_rev.linear.x <= -params.min_ackermann_linear_speed + 1e-6);

    CHECK(strat.isGoalReached(
        robot_sdk::Pose3D::from2D(1.99, 2.0, 0.51), diag_goal, params));
}

void testHolonomic3DStrategy() {
    std::cout << "[TEST] testHolonomic3DStrategy\n";
    robot_sdk::Holonomic3DStrategy strat;
    CHECK(strat.name() == "Holonomic3D");

    robot_sdk::MotionParams params;
    params.linear_speed = 0.8;
    params.angular_speed = 1.0;
    params.position_tolerance = 0.05;
    params.yaw_tolerance = 0.05;

    const robot_sdk::Pose3D current{robot_sdk::Vec3{0.0, 0.0, 0.0},
                                    robot_sdk::Quaternion::fromYaw(0.0)};
    const robot_sdk::Pose3D goal{robot_sdk::Vec3{2.0, 1.0, 1.5},
                                 robot_sdk::Quaternion::fromYaw(0.6)};

    const auto cmd = strat.computeVelocity(current, goal, params);
    CHECK(cmd.linear.x > 0.0);
    CHECK(cmd.linear.y > 0.0);
    CHECK(cmd.linear.z > 0.0);
    CHECK(cmd.angular.z > 0.0);

    // Body-frame projection check: rotated +90 deg, world +Y error is body +X
    const robot_sdk::Pose3D rotated{robot_sdk::Vec3{0.0, 0.0, 0.0},
                                    robot_sdk::Quaternion::fromYaw(kPi / 2.0)};
    const robot_sdk::Pose3D world_y{robot_sdk::Vec3{0.0, 2.0, 0.0},
                                    robot_sdk::Quaternion::fromYaw(kPi / 2.0)};
    const auto cmd_rot = strat.computeVelocity(rotated, world_y, params);
    CHECK(cmd_rot.linear.x > 0.0);
    CHECK_NEAR(cmd_rot.linear.y, 0.0, 1e-5);

    CHECK(strat.isGoalReached(
        robot_sdk::Pose3D{robot_sdk::Vec3{2.01, 0.99, 1.5},
                          robot_sdk::Quaternion::fromYaw(0.59)},
        goal, params));
}

void testMotionControllerClosedLoop() {
    std::cout << "[TEST] testMotionControllerClosedLoop\n";

    // 1. Missing odometry returns NoOdometry
    {
        auto transport = std::make_shared<robot_sdk::MockTransport>();
        robot_sdk::LimoRobot limo(transport);
        robot_sdk::MotionController ctrl(limo);
        const auto res = ctrl.moveDistance(1.0);
        CHECK(res == robot_sdk::MotionResult::NoOdometry);
    }

    // 2. Blocking moveDistance, turnAngle, goTo, followWaypoints with simulated odometry
    {
        auto transport = std::make_shared<robot_sdk::MockTransport>();
        robot_sdk::LimoConfig cfg;
        cfg.odom_topic = "/odom";
        cfg.max_linear_speed = 1.0;
        cfg.max_angular_speed = 2.0;

        robot_sdk::LimoRobot limo(transport, cfg);
        MockSimLoop sim(transport, cfg.cmd_vel_topic, cfg.odom_topic);
        robot_sdk::MotionController ctrl(limo);

        robot_sdk::MotionParams params;
        params.linear_speed = 0.8;
        params.angular_speed = 2.0;
        params.kp_linear = 2.0;
        params.kp_angular = 3.0;
        params.position_tolerance = 0.06;
        params.yaw_tolerance = 0.06;
        params.control_rate_hz = 50.0;
        params.timeout_sec = 15.0;

        // moveDistance(1.0)
        const auto res_move = ctrl.moveDistance(1.0, params);
        CHECK(res_move == robot_sdk::MotionResult::Succeeded);
        CHECK_NEAR(limo.getPose()->position.x, 1.0, 0.12);
        CHECK_NEAR(transport->lastTwist("/cmd_vel")->linear.x, 0.0, 1e-9);
        CHECK_NEAR(transport->lastTwist("/cmd_vel")->angular.z, 0.0, 1e-9);

        // turnAngle(pi / 2)
        const auto res_turn = ctrl.turnAngle(kPi / 2.0, params);
        CHECK(res_turn == robot_sdk::MotionResult::Succeeded);
        CHECK_NEAR(limo.getPose()->yaw(), kPi / 2.0, 0.12);
        CHECK_NEAR(transport->lastTwist("/cmd_vel")->angular.z, 0.0, 1e-9);

        // goTo(1.0, 1.0)
        const auto res_goto = ctrl.goTo(robot_sdk::Pose3D::from2D(1.0, 1.0, kPi / 2.0), params);
        CHECK(res_goto == robot_sdk::MotionResult::Succeeded);
        CHECK_NEAR(limo.getPose()->position.x, 1.0, 0.12);
        CHECK_NEAR(limo.getPose()->position.y, 1.0, 0.12);

        // followWaypoints
        const std::vector<robot_sdk::Pose3D> waypoints = {
            robot_sdk::Pose3D::from2D(0.5, 1.0, kPi),
            robot_sdk::Pose3D::from2D(0.5, 0.5, -kPi / 2.0)
        };
        const auto res_wp = ctrl.followWaypoints(waypoints, params);
        CHECK(res_wp == robot_sdk::MotionResult::Succeeded);
        CHECK_NEAR(limo.getPose()->position.x, 0.5, 0.12);
        CHECK_NEAR(limo.getPose()->position.y, 0.5, 0.12);

        // 3. Non-blocking moveDistanceAsync + cancel()
        auto future = ctrl.moveDistanceAsync(10.0, params);
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        CHECK(ctrl.isBusy());
        ctrl.cancel();
        const auto res_cancel = future.get();
        CHECK(res_cancel == robot_sdk::MotionResult::Cancelled);
        CHECK(!ctrl.isBusy());
        CHECK_NEAR(transport->lastTwist("/cmd_vel")->linear.x, 0.0, 1e-9);
        CHECK_NEAR(transport->lastTwist("/cmd_vel")->angular.z, 0.0, 1e-9);
    }
}

void testAckermannAutoDetectionAndClosedLoopSequence() {
    std::cout << "[TEST] testAckermannAutoDetectionAndClosedLoopSequence\n";

    // 1. Dynamic strategy sync after MotionController construction + full Ackermann sequence
    //    on a simulator where dyaw == 0 whenever vx == 0 (matching physical limo_base).
    {
        auto transport = std::make_shared<robot_sdk::MockTransport>();
        robot_sdk::LimoConfig cfg;
        cfg.odom_topic = "/wheel/odom";
        cfg.kinematics = robot_sdk::KinematicsType::DiffDrive;
        cfg.auto_detect_kinematics = true;
        cfg.min_ackermann_linear_speed = 0.20;

        robot_sdk::LimoRobot limo(transport, cfg);
        MockSimLoop sim(transport, cfg.cmd_vel_topic, cfg.odom_topic, {}, true /* ackermann_physics */);

        // Construct MotionController BEFORE /limo_status arrives (starts as DiffDrive)
        robot_sdk::MotionController ctrl(limo);
        CHECK(ctrl.strategy().name() == "DiffDrive");

        // Now /limo_status reports motion_mode = 1 (Ackermann)
        transport->injectLimoMotionMode("/limo_status", robot_sdk::KinematicsType::Ackermann);
        CHECK(limo.kinematics() == robot_sdk::KinematicsType::Ackermann);

        robot_sdk::MotionParams params;
        params.linear_speed = 0.35;
        params.angular_speed = 0.8;
        params.min_ackermann_linear_speed = 0.20;
        params.position_tolerance = 0.08;
        params.yaw_tolerance = 0.08;
        params.control_rate_hz = 50.0;
        params.timeout_sec = 15.0;

        // Run waypoint_demo sequence: moveDistance(2.0) -> turnAngle(-pi/2) -> moveDistance(1.0)
        const auto res1 = ctrl.moveDistance(2.0, params);
        CHECK(res1 == robot_sdk::MotionResult::Succeeded);
        CHECK(ctrl.strategy().name() == "Ackermann");
        CHECK_NEAR(limo.getPose()->position.x, 2.0, 0.15);

        const auto res2 = ctrl.turnAngle(-kPi / 2.0, params);
        CHECK(res2 == robot_sdk::MotionResult::Succeeded);
        CHECK_NEAR(limo.getPose()->yaw(), -kPi / 2.0, 0.12);

        const auto pose_after_turn = limo.getPose().value();
        const auto res3 = ctrl.moveDistance(1.0, params);
        CHECK(res3 == robot_sdk::MotionResult::Succeeded);
        CHECK_NEAR(limo.getPose()->position.y, pose_after_turn.position.y - 1.0, 0.20);
        CHECK_NEAR(transport->lastTwist("/cmd_vel")->linear.x, 0.0, 1e-9);
        CHECK_NEAR(transport->lastTwist("/cmd_vel")->angular.z, 0.0, 1e-9);
    }

    // 2. Explicit custom strategy is NOT overwritten when robot kinematics changes
    {
        auto transport = std::make_shared<robot_sdk::MockTransport>();
        robot_sdk::LimoRobot limo(transport);
        robot_sdk::MotionController custom_ctrl(
            limo, std::make_unique<robot_sdk::DiffDriveStrategy>());
        CHECK(custom_ctrl.strategy().name() == "DiffDrive");

        transport->injectLimoMotionMode("/limo_status", robot_sdk::KinematicsType::Ackermann);
        CHECK(limo.kinematics() == robot_sdk::KinematicsType::Ackermann);

        robot_sdk::Odometry odom;
        odom.pose = robot_sdk::Pose3D::from2D(0.0, 0.0, 0.0);
        transport->injectOdometry("/wheel/odom", odom);

        robot_sdk::MotionParams params;
        params.timeout_sec = 0.05;
        (void)custom_ctrl.turnAngle(0.5, params);
        CHECK(custom_ctrl.strategy().name() == "DiffDrive");
    }

    // 3. Ackermann moveDistance(2.0) succeeds cleanly even with lateral drift > position_tolerance
    {
        auto transport = std::make_shared<robot_sdk::MockTransport>();
        robot_sdk::LimoConfig cfg;
        cfg.odom_topic = "/wheel/odom";
        cfg.kinematics = robot_sdk::KinematicsType::Ackermann;
        cfg.auto_detect_kinematics = false;
        cfg.min_ackermann_linear_speed = 0.20;

        robot_sdk::LimoRobot limo(transport, cfg);
        // 0.08 m lateral drift per 1.0 m driven -> ~0.16 m drift over 2.0 m (> 0.08 m tolerance).
        MockSimLoop sim(
            transport,
            cfg.cmd_vel_topic,
            cfg.odom_topic,
            {},
            true /* ackermann_physics */,
            0.08 /* lateral_drift_ratio */);
        robot_sdk::MotionController ctrl(limo);

        robot_sdk::MotionParams params;
        params.linear_speed = 0.35;
        params.angular_speed = 0.8;
        params.min_ackermann_linear_speed = 0.20;
        params.position_tolerance = 0.08;
        params.yaw_tolerance = 0.08;
        params.control_rate_hz = 50.0;
        params.timeout_sec = 10.0;

        const auto res = ctrl.moveDistance(2.0, params);
        CHECK(res == robot_sdk::MotionResult::Succeeded);
        CHECK_NEAR(limo.getPose()->position.x, 2.0, 0.12);
        CHECK(std::abs(limo.getPose()->position.y) > params.position_tolerance);
        CHECK_NEAR(transport->lastTwist("/cmd_vel")->linear.x, 0.0, 1e-9);
        CHECK_NEAR(transport->lastTwist("/cmd_vel")->angular.z, 0.0, 1e-9);
    }
}

} // namespace

int main() {
    testDiffDriveStrategy();
    testAckermannStrategy();
    testHolonomic3DStrategy();
    testMotionControllerClosedLoop();
    testAckermannAutoDetectionAndClosedLoopSequence();

    std::cout << "\nSummary (test_motion_controller): "
              << (g_checks_run - g_checks_failed) << "/" << g_checks_run
              << " checks passed";
    if (g_checks_failed > 0) {
        std::cout << " (" << g_checks_failed << " FAILED)\n";
        return 1;
    }
    std::cout << "\n";
    return 0;
}
