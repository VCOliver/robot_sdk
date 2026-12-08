/**
 * @file test_robots_and_factory.cpp
 * @brief Unit tests for LimoRobot, BlueRov2Robot, GenericRobot, and RobotFactory.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <robot_sdk/robot_sdk.hpp>

namespace {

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

void testLimoRobot() {
    std::cout << "[TEST] testLimoRobot\n";
    auto transport = std::make_shared<robot_sdk::MockTransport>();

    // Default config uses physical LIMO "/wheel/odom" and "/limo_status" auto-detection
    robot_sdk::LimoConfig default_cfg;
    CHECK(default_cfg.odom_topic == "/wheel/odom");
    CHECK(default_cfg.status_topic == "/limo_status");
    CHECK(default_cfg.auto_detect_kinematics);
    CHECK(default_cfg.enable_arm);
    CHECK_NEAR(default_cfg.min_ackermann_linear_speed, 0.20, 1e-9);

    {
        robot_sdk::LimoRobot limo(transport, default_cfg);
        CHECK(limo.name() == "limo");
        CHECK(limo.config().odom_topic == "/wheel/odom");
        CHECK(limo.kinematics() == robot_sdk::KinematicsType::DiffDrive);
        CHECK(!limo.hasDetectedKinematics());
        CHECK(limo.lidar() != nullptr);
        CHECK(limo.imu() != nullptr);
        CHECK(limo.arm() != nullptr); // enable_arm is true by default
        CHECK(limo.arm()->commandMode() == robot_sdk::ArmCommandMode::Service);

        // Odometry subscription on "/wheel/odom"
        robot_sdk::Odometry odom;
        odom.pose = robot_sdk::Pose3D::from2D(1.5, -0.5, 0.3);
        transport->injectOdometry("/wheel/odom", odom);
        CHECK(limo.getOdometry().has_value());
        CHECK_NEAR(limo.getPose()->position.x, 1.5, 1e-9);

        // Velocity clamping
        robot_sdk::Twist excessive;
        excessive.linear.x = 5.0;
        excessive.angular.z = -5.0;
        limo.setVelocity(excessive);
        const auto tw = transport->lastTwist("/cmd_vel");
        CHECK(tw.has_value());
        CHECK_NEAR(tw->linear.x, default_cfg.max_linear_speed, 1e-9);
        CHECK_NEAR(tw->angular.z, -default_cfg.max_angular_speed, 1e-9);

        // Auto-detect Ackermann via MockTransport::injectLimoMotionMode("/limo_status", ...)
        transport->injectLimoMotionMode("/limo_status", robot_sdk::KinematicsType::Ackermann);
        CHECK(limo.hasDetectedKinematics());
        CHECK(limo.kinematics() == robot_sdk::KinematicsType::Ackermann);

        // Pure angular turn command (vx == 0, wz != 0) MUST enforce min_ackermann_linear_speed
        robot_sdk::Twist pure_turn;
        pure_turn.linear.x = 0.0;
        pure_turn.angular.z = -0.5;
        limo.setVelocity(pure_turn);
        const auto enforced_tw = transport->lastTwist("/cmd_vel");
        CHECK(enforced_tw.has_value());
        CHECK_NEAR(enforced_tw->linear.x, default_cfg.min_ackermann_linear_speed, 1e-9);
        CHECK_NEAR(enforced_tw->angular.z, -0.5, 1e-9);

        // Small negative vx with non-zero wz preserves negative sign while enforcing magnitude
        robot_sdk::Twist rev_turn;
        rev_turn.linear.x = -0.05;
        rev_turn.angular.z = 0.5;
        limo.setVelocity(rev_turn);
        const auto rev_tw = transport->lastTwist("/cmd_vel");
        CHECK(rev_tw.has_value());
        CHECK_NEAR(rev_tw->linear.x, -default_cfg.min_ackermann_linear_speed, 1e-9);
        CHECK_NEAR(rev_tw->angular.z, 0.5, 1e-9);

        // Above-threshold Ackermann command passes through unchanged
        robot_sdk::Twist ack_cmd;
        ack_cmd.linear.x = 0.3;
        ack_cmd.angular.z = 0.4;
        limo.setVelocity(ack_cmd);
        const auto ack_tw = transport->lastTwist("/cmd_vel");
        CHECK(ack_tw.has_value());
        CHECK_NEAR(ack_tw->linear.x, 0.3, 1e-9);
        CHECK_NEAR(ack_tw->angular.z, 0.4, 1e-9);

        // Auto-detect switching back to DiffDrive allows in-place rotation (vx == 0)
        transport->injectLimoMotionMode("/limo_status", robot_sdk::KinematicsType::DiffDrive);
        CHECK(limo.kinematics() == robot_sdk::KinematicsType::DiffDrive);
        limo.setVelocity(pure_turn);
        const auto diff_tw = transport->lastTwist("/cmd_vel");
        CHECK(diff_tw.has_value());
        CHECK_NEAR(diff_tw->linear.x, 0.0, 1e-9);
        CHECK_NEAR(diff_tw->angular.z, -0.5, 1e-9);
    }

    // auto_detect_kinematics = false ignores /limo_status updates
    {
        robot_sdk::LimoConfig fixed_cfg;
        fixed_cfg.auto_detect_kinematics = false;
        fixed_cfg.kinematics = robot_sdk::KinematicsType::DiffDrive;
        robot_sdk::LimoRobot fixed_limo(transport, fixed_cfg);
        transport->injectLimoMotionMode("/limo_status", robot_sdk::KinematicsType::Ackermann);
        CHECK(!fixed_limo.hasDetectedKinematics());
        CHECK(fixed_limo.kinematics() == robot_sdk::KinematicsType::DiffDrive);
    }

    // RAII stop() on destruction sends zero Twist
    const auto stopped = transport->lastTwist("/cmd_vel");
    CHECK(stopped.has_value());
    CHECK_NEAR(stopped->linear.x, 0.0, 1e-9);
    CHECK_NEAR(stopped->angular.z, 0.0, 1e-9);

    // Disabling ArmModule explicitly via enable_arm = false
    {
        robot_sdk::LimoConfig no_arm_cfg;
        no_arm_cfg.enable_arm = false;
        robot_sdk::LimoRobot no_arm_limo(transport, no_arm_cfg);
        CHECK(no_arm_limo.arm() == nullptr);
    }

    // ArmModule on physical LIMO is enabled by default in Service mode (listen_real_service)
    {
        robot_sdk::LimoConfig phys_arm_cfg;
        CHECK(phys_arm_cfg.enable_arm);
        CHECK(phys_arm_cfg.arm_command_mode == robot_sdk::ArmCommandMode::Service);

        robot_sdk::LimoRobot phys_limo(transport, phys_arm_cfg);
        CHECK(phys_limo.arm() != nullptr);
        CHECK(phys_limo.arm()->commandMode() == robot_sdk::ArmCommandMode::Service);
        CHECK(phys_limo.arm()->setCoords({120.0, -30.0, 210.0, 180.0, 0.0, -90.0}));
        const auto last_coords = transport->lastArmCoords("/set_coords");
        CHECK(last_coords.has_value());
        CHECK_NEAR(last_coords->x, 120.0, 1e-9);
        CHECK_NEAR(last_coords->z, 210.0, 1e-9);

        phys_limo.arm()->setJointPositionDeg(0, 30.0);
        const auto last_angles = transport->lastArmAnglesDeg("/set_angles");
        CHECK(last_angles.has_value());
        CHECK_NEAR((*last_angles)[0], 30.0, 1e-6);
    }

    // Explicit legacy ArmCommandMode::JointState on /joint_states
    {
        robot_sdk::LimoConfig js_arm_cfg;
        js_arm_cfg.arm_command_mode = robot_sdk::ArmCommandMode::JointState;
        CHECK(js_arm_cfg.arm_joint_cmd_topic == "/joint_states");

        robot_sdk::LimoRobot js_limo(transport, js_arm_cfg);
        CHECK(js_limo.arm() != nullptr);
        CHECK(js_limo.arm()->config().command_mode == robot_sdk::ArmCommandMode::JointState);
        js_limo.arm()->setJointPositionDeg(0, 30.0);
        const auto js = transport->lastJointState("/joint_states");
        CHECK(js.has_value());
        CHECK(js->positions.size() == 7);
        CHECK_NEAR(js->positions[0], 30.0 * 3.14159265358979323846 / 180.0, 1e-6);
    }

    // ArmModule + Gazebo PerJointScalar mode + custom sim odom topic
    robot_sdk::LimoConfig sim_arm_cfg;
    sim_arm_cfg.odom_topic = "/odom";
    sim_arm_cfg.arm_command_mode = robot_sdk::ArmCommandMode::PerJointScalar;
    robot_sdk::LimoRobot sim_limo(transport, sim_arm_cfg);
    CHECK(sim_limo.arm() != nullptr);
    CHECK(sim_limo.arm()->config().command_mode == robot_sdk::ArmCommandMode::PerJointScalar);
    sim_limo.arm()->setGripper(-0.3);
    CHECK_NEAR(transport->lastScalar("/arm/gripper/cmd_pos").value_or(0.0), -0.3, 1e-9);

    robot_sdk::Odometry sim_odom;
    sim_odom.pose = robot_sdk::Pose3D::from2D(2.0, 3.0, 0.0);
    transport->injectOdometry("/odom", sim_odom);
    CHECK(sim_limo.getPose().has_value());
    CHECK_NEAR(sim_limo.getPose()->position.x, 2.0, 1e-9);
}

std::array<double, 6> readThrusters(const robot_sdk::MockTransport& transport) {
    std::array<double, 6> t{};
    for (std::size_t i = 0; i < 6; ++i) {
        const std::string topic = "/bluerov2/cmd_thruster" + std::to_string(i + 1);
        t[i] = transport.lastScalar(topic).value_or(9999.0);
    }
    return t;
}

void testBlueRov2Robot() {
    std::cout << "[TEST] testBlueRov2Robot\n";
    auto transport = std::make_shared<robot_sdk::MockTransport>();

    {
        robot_sdk::BlueRov2Robot rov(transport);
        CHECK(rov.name() == "bluerov2");
        CHECK(rov.kinematics() == robot_sdk::KinematicsType::Holonomic3D);
        CHECK(rov.lidar() != nullptr);

        // Verify Ping360 sonar on /bluerov2/sonar
        robot_sdk::LaserScan sonar;
        sonar.range_min = 0.3f;
        sonar.range_max = 30.0f;
        sonar.ranges = {4.2f, 2.5f};
        transport->injectLaserScan("/bluerov2/sonar", sonar);
        CHECK(rov.lidar()->hasData());
        CHECK_NEAR(rov.lidar()->latest()->minRange(), 2.5f, 1e-5);

        // 1. Forward (+vx): t1<0, t2<0, t3<0, t4<0, t5==0, t6==0
        rov.setVelocity({{0.5, 0.0, 0.0}, {0.0, 0.0, 0.0}});
        auto t = readThrusters(*transport);
        CHECK(t[0] < 0.0 && t[1] < 0.0 && t[2] < 0.0 && t[3] < 0.0);
        CHECK_NEAR(t[4], 0.0, 1e-9);
        CHECK_NEAR(t[5], 0.0, 1e-9);

        // 2. Backward (-vx): t1>0, t2>0, t3>0, t4>0, t5==0, t6==0
        rov.setVelocity({{-0.5, 0.0, 0.0}, {0.0, 0.0, 0.0}});
        t = readThrusters(*transport);
        CHECK(t[0] > 0.0 && t[1] > 0.0 && t[2] > 0.0 && t[3] > 0.0);
        CHECK_NEAR(t[4], 0.0, 1e-9);
        CHECK_NEAR(t[5], 0.0, 1e-9);

        // 3. Strafe Left (+vy): t1<0, t2>0, t3>0, t4<0, t5==0, t6==0
        rov.setVelocity({{0.0, 0.5, 0.0}, {0.0, 0.0, 0.0}});
        t = readThrusters(*transport);
        CHECK(t[0] < 0.0 && t[1] > 0.0 && t[2] > 0.0 && t[3] < 0.0);
        CHECK_NEAR(t[4], 0.0, 1e-9);
        CHECK_NEAR(t[5], 0.0, 1e-9);

        // 4. Yaw Left (+wz): t1<0, t2>0, t3<0, t4>0, t5==0, t6==0
        rov.setVelocity({{0.0, 0.0, 0.0}, {0.0, 0.0, 0.5}});
        t = readThrusters(*transport);
        CHECK(t[0] < 0.0 && t[1] > 0.0 && t[2] < 0.0 && t[3] > 0.0);
        CHECK_NEAR(t[4], 0.0, 1e-9);
        CHECK_NEAR(t[5], 0.0, 1e-9);

        // 5. Heave Up (+vz): t1==0, t2==0, t3==0, t4==0, t5>0, t6<0
        rov.setVelocity({{0.0, 0.0, 0.5}, {0.0, 0.0, 0.0}});
        t = readThrusters(*transport);
        CHECK_NEAR(t[0], 0.0, 1e-9);
        CHECK_NEAR(t[1], 0.0, 1e-9);
        CHECK_NEAR(t[2], 0.0, 1e-9);
        CHECK_NEAR(t[3], 0.0, 1e-9);
        CHECK(t[4] > 0.0 && t[5] < 0.0);

        // Thrust clamping
        rov.setThrusters({50.0, -50.0, 25.0, -25.0, 100.0, -100.0});
        t = readThrusters(*transport);
        for (double val : t) {
            CHECK(std::abs(val) <= rov.config().max_thrust_n + 1e-9);
        }
        CHECK_NEAR(t[0], 20.0, 1e-9);
        CHECK_NEAR(t[1], -20.0, 1e-9);

        // Camera tilt clamping
        rov.setCameraTilt(5.0);
        CHECK_NEAR(transport->lastScalar("/bluerov2/cmd_tilt").value_or(0.0),
                   rov.config().tilt_max_rad, 1e-6);
        rov.setCameraTilt(-5.0);
        CHECK_NEAR(transport->lastScalar("/bluerov2/cmd_tilt").value_or(0.0),
                   rov.config().tilt_min_rad, 1e-6);
        rov.setCameraTilt(0.25);
        CHECK_NEAR(transport->lastScalar("/bluerov2/cmd_tilt").value_or(0.0), 0.25, 1e-9);

        // Non-zero velocity before destruction
        rov.setVelocity({{0.4, 0.0, 0.2}, {0.0, 0.0, 0.0}});
    }

    // RAII stop() zeroes all 6 thrusters
    const auto stopped = readThrusters(*transport);
    for (double val : stopped) {
        CHECK_NEAR(val, 0.0, 1e-9);
    }
}

class DummyCustomRobot : public robot_sdk::IRobot {
public:
    explicit DummyCustomRobot(std::shared_ptr<robot_sdk::ITransport> transport)
        : IRobot(std::move(transport)) {
        subscribeOdometryTopic("/dummy/odom");
        registerSafeStop();
    }
    ~DummyCustomRobot() override { stop(); }
    std::string name() const override { return "dummy_custom"; }
    robot_sdk::KinematicsType kinematics() const override {
        return robot_sdk::KinematicsType::DiffDrive;
    }
    void setVelocity(const robot_sdk::Twist& cmd) override {
        transport_->publishTwist("/dummy/cmd_vel", cmd);
    }
    void stop() override {
        if (transport_) {
            transport_->publishTwist("/dummy/cmd_vel", robot_sdk::Twist{});
        }
    }
};

void testGenericRobotAndFactory() {
    std::cout << "[TEST] testGenericRobotAndFactory\n";
    auto transport = std::make_shared<robot_sdk::MockTransport>();

    {
        robot_sdk::GenericRobotConfig cfg;
        cfg.name = "custom_ugv";
        cfg.cmd_vel_topic = "/ugv/cmd_vel";
        cfg.odom_topic = "/ugv/odom";
        cfg.max_linear_speed = 0.8;
        cfg.max_angular_speed = 1.2;

        auto gen = robot_sdk::RobotFactory::createGeneric(transport, cfg);
        CHECK(gen != nullptr);
        CHECK(gen->name() == "custom_ugv");
        gen->setVelocity({{3.0, 0.0, 0.0}, {0.0, 0.0, -3.0}});
        CHECK_NEAR(transport->lastTwist("/ugv/cmd_vel")->linear.x, 0.8, 1e-9);
        CHECK_NEAR(transport->lastTwist("/ugv/cmd_vel")->angular.z, -1.2, 1e-9);
    }
    CHECK_NEAR(transport->lastTwist("/ugv/cmd_vel")->linear.x, 0.0, 1e-9);

    // Typed factory helpers
    auto limo = robot_sdk::RobotFactory::createLimo(transport);
    CHECK(limo != nullptr);
    CHECK(limo->config().odom_topic == "/wheel/odom");

    auto rov = robot_sdk::RobotFactory::createBlueRov2(transport);
    CHECK(rov != nullptr);
    CHECK(rov->name() == "bluerov2");

    // Singleton registry built-ins
    auto& factory = robot_sdk::RobotFactory::instance();
    auto r_limo = factory.create("limo", transport);
    auto r_limo_sim = factory.create("limo_sim", transport);
    auto r_rov = factory.create("bluerov2", transport);
    auto r_gen = factory.create("generic", transport);
    auto r_unknown = factory.create("nonexistent_robot", transport);

    CHECK(r_limo != nullptr && r_limo->name() == "limo");
    CHECK(r_limo_sim != nullptr && r_limo_sim->name() == "limo");
    CHECK(r_rov != nullptr && r_rov->name() == "bluerov2");
    CHECK(r_gen != nullptr);
    CHECK(r_unknown == nullptr);

    // Custom registration
    factory.registerRobot("dummy_custom", [](std::shared_ptr<robot_sdk::ITransport> t) {
        return std::make_unique<DummyCustomRobot>(std::move(t));
    });
    const auto types = factory.registeredTypes();
    CHECK(std::find(types.begin(), types.end(), "dummy_custom") != types.end());

    auto custom = factory.create("dummy_custom", transport);
    CHECK(custom != nullptr);
    CHECK(custom->name() == "dummy_custom");
}

} // namespace

int main() {
    testLimoRobot();
    testBlueRov2Robot();
    testGenericRobotAndFactory();

    std::cout << "\nSummary (test_robots_and_factory): "
              << (g_checks_run - g_checks_failed) << "/" << g_checks_run
              << " checks passed";
    if (g_checks_failed > 0) {
        std::cout << " (" << g_checks_failed << " FAILED)\n";
        return 1;
    }
    std::cout << "\n";
    return 0;
}
