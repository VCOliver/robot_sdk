/**
 * @file test_transport_and_modules.cpp
 * @brief Unit tests for MockTransport, SubscriptionHandle, and composable modules.
 */

#include <array>
#include <cmath>
#include <iostream>
#include <limits>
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

void testMockTransportPubSub() {
    std::cout << "[TEST] testMockTransportPubSub\n";
    robot_sdk::MockTransport transport;

    // Twist
    CHECK(!transport.lastTwist("/cmd_vel").has_value());
    robot_sdk::Twist tw1;
    tw1.linear = {0.3, 0.1, 0.0};
    tw1.angular = {0.0, 0.0, 0.5};
    robot_sdk::Twist tw2;
    tw2.linear = {0.0, 0.0, 0.0};
    transport.publishTwist("/cmd_vel", tw1);
    transport.publishTwist("/cmd_vel", tw2);
    CHECK(transport.twistHistory("/cmd_vel").size() == 2);
    CHECK(transport.lastTwist("/cmd_vel").has_value());
    CHECK_NEAR(transport.lastTwist("/cmd_vel")->linear.x, 0.0, 1e-9);
    CHECK_NEAR(transport.twistHistory("/cmd_vel")[0].angular.z, 0.5, 1e-9);

    // Scalar publish + subscribe
    double received_scalar = 0.0;
    int scalar_count = 0;
    auto scalar_sub = transport.subscribeScalar("/scalar", [&](double v) {
        received_scalar = v;
        ++scalar_count;
    });
    transport.publishScalar("/scalar", 12.5);
    transport.publishScalar("/scalar", -3.25);
    CHECK(transport.scalarHistory("/scalar").size() == 2);
    CHECK_NEAR(transport.lastScalar("/scalar").value_or(0.0), -3.25, 1e-9);
    transport.injectScalar("/scalar", 42.0);
    CHECK(scalar_count == 1);
    CHECK_NEAR(received_scalar, 42.0, 1e-9);

    // Bool, String, Vector3
    transport.publishBool("/flag", true);
    CHECK(transport.lastBool("/flag").has_value());
    CHECK(*transport.lastBool("/flag") == true);

    transport.publishString("/status", "ready");
    CHECK(transport.lastString("/status").has_value());
    CHECK(*transport.lastString("/status") == "ready");

    transport.publishVector3("/vec", robot_sdk::Vec3{1.0, -2.0, 3.5});
    CHECK(transport.lastVector3("/vec").has_value());
    CHECK_NEAR(transport.lastVector3("/vec")->x, 1.0, 1e-9);
    CHECK_NEAR(transport.lastVector3("/vec")->y, -2.0, 1e-9);
    CHECK_NEAR(transport.lastVector3("/vec")->z, 3.5, 1e-9);

    // Odometry
    robot_sdk::Odometry received_odom;
    int odom_count = 0;
    auto odom_sub = transport.subscribeOdometry("/odom", [&](const robot_sdk::Odometry& msg) {
        received_odom = msg;
        ++odom_count;
    });
    robot_sdk::Odometry odom;
    odom.timestamp_sec = 1.5;
    odom.frame_id = "odom";
    odom.pose = robot_sdk::Pose3D::from2D(1.2, -0.4, 0.7);
    transport.injectOdometry("/odom", odom);
    CHECK(odom_count == 1);
    CHECK_NEAR(received_odom.pose.position.x, 1.2, 1e-9);
    CHECK_NEAR(received_odom.pose.yaw(), 0.7, 1e-6);

    // LaserScan
    int scan_count = 0;
    auto scan_sub = transport.subscribeLaserScan("/scan", [&](const robot_sdk::LaserScan& s) {
        scan_count += static_cast<int>(s.ranges.size());
    });
    robot_sdk::LaserScan scan;
    scan.ranges = {1.0f, 2.0f, 3.0f};
    transport.injectLaserScan("/scan", scan);
    CHECK(scan_count == 3);

    // ImuData
    double imu_gz = 0.0;
    auto imu_sub = transport.subscribeImu("/imu", [&](const robot_sdk::ImuData& d) {
        imu_gz = d.angular_velocity.z;
    });
    robot_sdk::ImuData imu;
    imu.angular_velocity.z = 0.42;
    transport.injectImu("/imu", imu);
    CHECK_NEAR(imu_gz, 0.42, 1e-9);

    // ImageData
    uint32_t img_w = 0;
    auto img_sub = transport.subscribeImage("/image", [&](const robot_sdk::ImageData& img) {
        img_w = img.width;
    });
    robot_sdk::ImageData img;
    img.width = 640;
    img.height = 480;
    img.encoding = "rgb8";
    img.data = {1, 2, 3};
    transport.injectImage("/image", img);
    CHECK(img_w == 640);

    // JointState publish + history + subscribe
    CHECK(!transport.lastJointState("/joint_states").has_value());
    CHECK(transport.jointStateHistory("/joint_states").empty());

    robot_sdk::JointState pub_js1;
    pub_js1.names = {"joint2_to_joint1", "gripper_controller"};
    pub_js1.positions = {0.5, -0.2};
    robot_sdk::JointState pub_js2;
    pub_js2.names = {"joint2_to_joint1", "gripper_controller"};
    pub_js2.positions = {-0.3, 0.1};
    transport.publishJointState("/joint_states", pub_js1);
    transport.publishJointState("/joint_states", pub_js2);
    CHECK(transport.jointStateHistory("/joint_states").size() == 2);
    CHECK(transport.lastJointState("/joint_states").has_value());
    CHECK_NEAR(transport.lastJointState("/joint_states")->positions[0], -0.3, 1e-9);
    CHECK_NEAR(transport.jointStateHistory("/joint_states")[0].positions[1], -0.2, 1e-9);

    std::string joint0;
    auto js_sub = transport.subscribeJointState("/joint_states", [&](const robot_sdk::JointState& js) {
        if (!js.names.empty()) {
            joint0 = js.names[0];
        }
    });
    robot_sdk::JointState js;
    js.names = {"joint1"};
    js.positions = {0.25};
    transport.injectJointState("/joint_states", js);
    CHECK(joint0 == "joint1");
}

void testSubscriptionHandleRaiiAndMove() {
    std::cout << "[TEST] testSubscriptionHandleRaiiAndMove\n";
    robot_sdk::MockTransport transport;
    int count = 0;

    {
        auto h1 = transport.subscribeScalar("/s", [&](double) { ++count; });
        CHECK(static_cast<bool>(h1));
        CHECK(h1.id() != 0);

        transport.injectScalar("/s", 1.0);
        CHECK(count == 1);

        // Move construct transfers ownership
        robot_sdk::SubscriptionHandle h2(std::move(h1));
        CHECK(!static_cast<bool>(h1));
        CHECK(h1.id() == 0);
        CHECK(static_cast<bool>(h2));

        transport.injectScalar("/s", 2.0);
        CHECK(count == 2);

        // Move assign transfers ownership and keeps subscription active
        robot_sdk::SubscriptionHandle h3;
        h3 = std::move(h2);
        CHECK(!static_cast<bool>(h2));
        CHECK(static_cast<bool>(h3));

        transport.injectScalar("/s", 3.0);
        CHECK(count == 3);

        // Explicit reset unsubscribes immediately
        h3.reset();
        CHECK(!static_cast<bool>(h3));
        CHECK(h3.id() == 0);
        transport.injectScalar("/s", 4.0);
        CHECK(count == 3);
    }

    // Scope exit also unsubscribes automatically
    {
        auto scoped = transport.subscribeScalar("/s", [&](double) { ++count; });
        transport.injectScalar("/s", 5.0);
        CHECK(count == 4);
    }
    transport.injectScalar("/s", 6.0);
    CHECK(count == 4);
}

void testSensorModulesAndLidarMinRange() {
    std::cout << "[TEST] testSensorModulesAndLidarMinRange\n";
    robot_sdk::MockTransport transport;

    // LidarModule + LaserScan::minRange()
    robot_sdk::LidarModule lidar("/scan");
    CHECK(lidar.name() == "lidar");
    CHECK(lidar.topic() == "/scan");
    CHECK(!lidar.hasData());
    CHECK(!lidar.latest().has_value());

    int cb_hits = 0;
    float cb_min_range = 0.0f;
    lidar.onUpdate([&](const robot_sdk::LaserScan& scan) {
        ++cb_hits;
        cb_min_range = scan.minRange();
    });
    lidar.attach(transport);

    robot_sdk::LaserScan scan;
    scan.range_min = 0.15f;
    scan.range_max = 12.0f;
    scan.ranges = {
        std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity(),
        0.05f,   // below range_min -> ignored
        15.0f,   // above range_max -> ignored
        3.4f,
        0.85f,   // expected valid minimum
        2.1f
    };
    transport.injectLaserScan("/scan", scan);
    CHECK(lidar.hasData());
    CHECK(cb_hits == 1);
    CHECK_NEAR(cb_min_range, 0.85f, 1e-5);
    CHECK_NEAR(lidar.latest()->minRange(), 0.85f, 1e-5);

    // Scan with only invalid rays returns +infinity
    robot_sdk::LaserScan invalid_scan;
    invalid_scan.range_min = 0.2f;
    invalid_scan.range_max = 5.0f;
    invalid_scan.ranges = {std::numeric_limits<float>::quiet_NaN(), 0.1f, 9.0f};
    transport.injectLaserScan("/scan", invalid_scan);
    CHECK(std::isinf(lidar.latest()->minRange()));

    // Detach stops future updates
    lidar.detach();
    transport.injectLaserScan("/scan", scan);
    CHECK(cb_hits == 2); // unchanged after detach (2 injections while attached)

    // ImuModule
    robot_sdk::ImuModule imu("/imu");
    CHECK(imu.name() == "imu");
    imu.attach(transport);
    robot_sdk::ImuData imu_msg;
    imu_msg.orientation = robot_sdk::Quaternion::fromYaw(1.1);
    imu_msg.linear_acceleration = {0.1, 0.2, 9.81};
    transport.injectImu("/imu", imu_msg);
    CHECK(imu.hasData());
    CHECK_NEAR(imu.latest()->orientation.yaw(), 1.1, 1e-6);
    CHECK_NEAR(imu.latest()->linear_acceleration.z, 9.81, 1e-6);

    // CameraModule
    robot_sdk::CameraModule cam("/camera/color/image_raw");
    CHECK(cam.name() == "camera");
    cam.attach(transport);
    robot_sdk::ImageData img_msg;
    img_msg.width = 320;
    img_msg.height = 240;
    img_msg.encoding = "bgr8";
    img_msg.data = {10, 20, 30, 40};
    transport.injectImage("/camera/color/image_raw", img_msg);
    CHECK(cam.hasData());
    CHECK(cam.latest()->width == 320);
    CHECK(cam.latest()->height == 240);
    CHECK(cam.latest()->encoding == "bgr8");
    CHECK(cam.latest()->data.size() == 4);

    // JointStateModule
    robot_sdk::JointStateModule js_mod("/joint_states");
    CHECK(js_mod.name() == "joint_states");
    js_mod.attach(transport);
    robot_sdk::JointState js;
    js.names = {"wheel_fl", "wheel_fr"};
    js.positions = {1.0, -1.0};
    transport.injectJointState("/joint_states", js);
    CHECK(js_mod.hasData());
    CHECK(js_mod.latest()->names.size() == 2);
}

void testArmModulePerJointScalar() {
    std::cout << "[TEST] testArmModulePerJointScalar\n";
    robot_sdk::MockTransport transport;
    robot_sdk::ArmConfig cfg = robot_sdk::ArmConfig::fromPrefix("/arm/joint");
    CHECK(cfg.command_mode == robot_sdk::ArmCommandMode::PerJointScalar);
    robot_sdk::ArmModule arm(cfg);

    CHECK(arm.name() == "arm");
    CHECK(!arm.getJointStates().has_value());

    arm.attach(transport);

    const std::array<double, 6> pose = {0.1, -0.2, 0.3, -0.4, 0.5, -0.6};
    arm.setJointPositions(pose);
    for (std::size_t i = 0; i < 6; ++i) {
        const std::string topic = "/arm/joint" + std::to_string(i + 1) + "/cmd_pos";
        CHECK(transport.lastScalar(topic).has_value());
        CHECK_NEAR(*transport.lastScalar(topic), pose[i], 1e-9);
    }

    arm.setJointPosition(2, 1.25);
    CHECK_NEAR(*transport.lastScalar("/arm/joint3/cmd_pos"), 1.25, 1e-9);

    // Clamping in PerJointScalar mode (J1-J5 +/-165 deg, J6 +/-175 deg)
    arm.setJointPositionDeg(0, 200.0);
    CHECK_NEAR(*transport.lastScalar("/arm/joint1/cmd_pos"), 2.8797932658, 1e-6);
    arm.setJointPositionDeg(5, -200.0);
    CHECK_NEAR(*transport.lastScalar("/arm/joint6/cmd_pos"), -3.0543261910, 1e-6);

    // Out-of-bounds joint index should safely do nothing
    arm.setJointPosition(6, 9.9);
    CHECK_NEAR(*transport.lastScalar("/arm/joint6/cmd_pos"), -3.0543261910, 1e-6);

    // Gripper clamping to [-0.74, 0.15]
    arm.setGripper(-5.0);
    CHECK_NEAR(*transport.lastScalar("/arm/gripper/cmd_pos"), -0.74, 1e-9);

    arm.setGripper(5.0);
    CHECK_NEAR(*transport.lastScalar("/arm/gripper/cmd_pos"), 0.15, 1e-9);

    arm.setGripper(-0.2);
    CHECK_NEAR(*transport.lastScalar("/arm/gripper/cmd_pos"), -0.2, 1e-9);

    // JointState feedback
    robot_sdk::JointState js;
    js.names = {"joint1", "joint2"};
    js.positions = {0.11, -0.22};
    transport.injectJointState("/joint_states", js);
    CHECK(arm.getJointStates().has_value());
    CHECK_NEAR(arm.getJointStates()->positions[0], 0.11, 1e-9);

    arm.detach();
}

void testArmModuleJointStateAndSafety() {
    std::cout << "[TEST] testArmModuleJointStateAndSafety\n";
    robot_sdk::MockTransport transport;

    // Explicit ArmCommandMode::JointState targets legacy slider_control on /joint_states
    robot_sdk::ArmConfig js_cfg;
    js_cfg.command_mode = robot_sdk::ArmCommandMode::JointState;
    CHECK(js_cfg.joint_cmd_topic == "/joint_states");
    CHECK(js_cfg.joint_names[0] == "joint2_to_joint1");
    CHECK(js_cfg.joint_names[5] == "joint6output_to_joint6");
    CHECK(js_cfg.joint_names[6] == "gripper_controller");

    js_cfg.initial_gripper_rad = -0.15;

    std::size_t count_before_destroy = 0;
    {
        robot_sdk::ArmModule arm(js_cfg);
        CHECK_NEAR(arm.targetGripperPosition(), -0.15, 1e-9);
        arm.attach(transport);
        CHECK(!transport.lastJointState("/joint_states").has_value());

        // setJointPositions publishes 7-element JointState preserving initial_gripper_rad
        arm.setJointPositions({0.2, -0.3, 0.4, -0.5, 0.6, -0.7});
        auto last = transport.lastJointState("/joint_states");
        CHECK(last.has_value());
        CHECK(last->names.size() == 7);
        CHECK(last->positions.size() == 7);
        CHECK(last->names[0] == "joint2_to_joint1");
        CHECK(last->names[6] == "gripper_controller");
        CHECK_NEAR(last->positions[0], 0.2, 1e-9);
        CHECK_NEAR(last->positions[5], -0.7, 1e-9);
        CHECK_NEAR(last->positions[6], -0.15, 1e-9);

        // openGripper/closeGripper/setGripper preserve all 6 joints
        arm.openGripper();
        last = transport.lastJointState("/joint_states");
        CHECK(last.has_value());
        CHECK_NEAR(last->positions[0], 0.2, 1e-9);
        CHECK_NEAR(last->positions[5], -0.7, 1e-9);
        CHECK_NEAR(last->positions[6], 0.15, 1e-9);
        CHECK_NEAR(arm.targetGripperPosition(), 0.15, 1e-9);

        arm.closeGripper();
        last = transport.lastJointState("/joint_states");
        CHECK_NEAR(last->positions[0], 0.2, 1e-9);
        CHECK_NEAR(last->positions[6], -0.74, 1e-9);

        // setJointPositionsDeg + default clamping (+/-165 deg J1-J5, +/-175 deg J6)
        arm.setJointPositionsDeg({180.0, -180.0, 90.0, -90.0, 45.0, 190.0});
        const auto deg_targets = arm.targetJointPositionsDeg();
        CHECK_NEAR(deg_targets[0], 165.0, 1e-4);
        CHECK_NEAR(deg_targets[1], -165.0, 1e-4);
        CHECK_NEAR(deg_targets[2], 90.0, 1e-4);
        CHECK_NEAR(deg_targets[3], -90.0, 1e-4);
        CHECK_NEAR(deg_targets[4], 45.0, 1e-4);
        CHECK_NEAR(deg_targets[5], 175.0, 1e-4);

        last = transport.lastJointState("/joint_states");
        CHECK_NEAR(last->positions[6], -0.74, 1e-9); // gripper still preserved!

        // setJointPositionDeg on a single joint preserves others + gripper
        arm.setJointPositionDeg(2, -30.0);
        CHECK_NEAR(arm.targetJointPositionsDeg()[2], -30.0, 1e-4);
        CHECK_NEAR(arm.targetJointPositionsDeg()[0], 165.0, 1e-4);

        // Runtime joint limit: lock Joint 2 to [0, 0] deg
        arm.setJointLimitDeg(1, 0.0, 0.0);
        arm.setJointPositionDeg(1, 45.0);
        CHECK_NEAR(arm.targetJointPositions()[1], 0.0, 1e-9);

        // goHome sets all 6 joints to 0.0 rad while preserving gripper
        arm.goHome();
        last = transport.lastJointState("/joint_states");
        for (std::size_t i = 0; i < 6; ++i) {
            CHECK_NEAR(last->positions[i], 0.0, 1e-9);
            CHECK_NEAR(arm.targetJointPositions()[i], 0.0, 1e-9);
        }
        CHECK_NEAR(last->positions[6], -0.74, 1e-9);

        // Reversed bounds safety on ArmConfig::setJointLimitDeg & runtime setJointLimitsDeg
        robot_sdk::ArmConfig rev_cfg;
        rev_cfg.setJointLimitDeg(0, 30.0, -30.0);
        CHECK(rev_cfg.joint_min_rad[0] <= rev_cfg.joint_max_rad[0]);
        arm.setJointLimitsDeg({10.0, 10.0, 10.0, 10.0, 10.0, 10.0},
                              {-10.0, -10.0, -10.0, -10.0, -10.0, -10.0});
        arm.setJointPositionDeg(0, 50.0);
        CHECK_NEAR(arm.targetJointPositionsDeg()[0], 10.0, 1e-4);

        count_before_destroy = transport.jointStateHistory("/joint_states").size();
        arm.detach();
        CHECK(transport.jointStateHistory("/joint_states").size() == count_before_destroy);
    }

    // ~ArmModule() MUST NOT publish any command on destruction (holds current position)
    CHECK(transport.jointStateHistory("/joint_states").size() == count_before_destroy);

    // Non-Service mode returns false / nullopt for Cartesian coordinate services
    robot_sdk::ArmModule js_arm(js_cfg);
    js_arm.attach(transport);
    CHECK(!js_arm.setCoords({100.0, 0.0, 200.0, 180.0, 0.0, 0.0}));
    CHECK(!js_arm.getCoords().has_value());
}

void testArmModuleServiceModeAndCoordLimits() {
    std::cout << "[TEST] testArmModuleServiceModeAndCoordLimits\n";
    robot_sdk::MockTransport transport;

    // ArmMoveMode string conversion
    CHECK(std::string(robot_sdk::toString(robot_sdk::ArmMoveMode::Angular)) == "Angular");
    CHECK(std::string(robot_sdk::toString(robot_sdk::ArmMoveMode::Linear)) == "Linear");

    // Default ArmConfig selects Service mode (listen_real_service) with myCobot workspace limits
    robot_sdk::ArmConfig default_cfg;
    CHECK(default_cfg.command_mode == robot_sdk::ArmCommandMode::Service);
    CHECK(default_cfg.set_coords_service == "/set_coords");
    CHECK(default_cfg.get_coords_service == "/get_coords");
    CHECK(default_cfg.set_angles_service == "/set_angles");
    CHECK(default_cfg.get_angles_service == "/get_angles");
    CHECK(default_cfg.set_gripper_service == "/set_gripper");
    CHECK(default_cfg.default_speed == 30);
    CHECK(default_cfg.default_move_mode == robot_sdk::ArmMoveMode::Linear);

    // ArmCoordLimits::isWithin / clamp / reversed bounds safety
    const robot_sdk::ArmCoordLimits default_limits;
    CHECK(default_limits.isWithin({100.0, -50.0, 200.0, 180.0, 0.0, -90.0}));
    CHECK(!default_limits.isWithin({300.0, 0.0, 200.0, 0.0, 0.0, 0.0}));
    CHECK(!default_limits.isWithin({0.0, 0.0, -20.0, 0.0, 0.0, 0.0}));
    CHECK(!default_limits.isWithin({std::numeric_limits<double>::quiet_NaN(), 0.0, 200.0, 0.0, 0.0, 0.0}));

    robot_sdk::ArmCoordLimits reversed_limits;
    reversed_limits.x_min = 120.0;
    reversed_limits.x_max = -120.0;
    const auto rev_clamped = reversed_limits.clamp({200.0, 0.0, 100.0, 0.0, 0.0, 0.0});
    CHECK_NEAR(rev_clamped.x, 120.0, 1e-9);
    CHECK(reversed_limits.isWithin({0.0, 0.0, 100.0, 0.0, 0.0, 0.0}));

    std::size_t coords_count_before_destroy = 0;
    {
        robot_sdk::ArmModule arm;
        CHECK(arm.commandMode() == robot_sdk::ArmCommandMode::Service);

        // Detached calls must fail safely
        CHECK(!arm.setCoords({100.0, 0.0, 200.0, 180.0, 0.0, 0.0}));
        CHECK(!arm.getCoords().has_value());

        arm.attach(transport);

        // Valid Cartesian command (inside both box bounds and 300 mm spherical reach)
        const robot_sdk::ArmCoords valid_pose{150.0, -40.0, 210.0, 175.0, -5.0, -90.0};
        CHECK(arm.isCoordsReachable(valid_pose));
        CHECK(!arm.validateCoords(valid_pose).has_value());
        CHECK(arm.setCoords(valid_pose));
        CHECK(arm.lastError().empty());
        auto last_c = transport.lastArmCoords("/set_coords");
        CHECK(last_c.has_value());
        CHECK_NEAR(last_c->x, 150.0, 1e-9);
        CHECK_NEAR(last_c->y, -40.0, 1e-9);
        CHECK_NEAR(last_c->z, 210.0, 1e-9);
        CHECK_NEAR(last_c->rx, 175.0, 1e-9);
        CHECK_NEAR(last_c->ry, -5.0, 1e-9);
        CHECK_NEAR(last_c->rz, -90.0, 1e-9);

        // Out-of-box Cartesian coordinates are rejected without sending to transport
        const std::size_t before_oob = transport.armCoordsHistory("/set_coords").size();
        const robot_sdk::ArmCoords oob_pose{500.0, -500.0, -100.0, 250.0, -250.0, 300.0};
        CHECK(!arm.isCoordsReachable(oob_pose));
        CHECK(arm.validateCoords(oob_pose).has_value());
        CHECK(!arm.setCoords(oob_pose, 45, robot_sdk::ArmMoveMode::Angular));
        CHECK(!arm.lastError().empty());
        CHECK(transport.armCoordsHistory("/set_coords").size() == before_oob);

        // Inside box bounds, but beyond spherical reach from shoulder (0, 0, 131.56):
        // dist = sqrt(250^2 + 250^2 + (400 - 131.56)^2) ~ 444 mm > 300 mm
        const robot_sdk::ArmCoords corner_pose{250.0, 250.0, 400.0, 0.0, 0.0, 0.0};
        CHECK(arm.coordLimits().isWithin(corner_pose));
        CHECK(!arm.coordLimits().isReachable(corner_pose));
        CHECK(!arm.isCoordsReachable(corner_pose));
        CHECK(arm.validateCoords(corner_pose).has_value());
        CHECK(!arm.setCoords(corner_pose));
        CHECK(arm.lastError().find("spherical reach") != std::string::npos);
        CHECK(transport.armCoordsHistory("/set_coords").size() == before_oob);

        // Custom runtime ArmCoordLimits
        robot_sdk::ArmCoordLimits custom_limits;
        custom_limits.x_min = -100.0;
        custom_limits.x_max = 100.0;
        custom_limits.z_min = 50.0;
        custom_limits.z_max = 300.0;
        arm.setCoordLimits(custom_limits);
        CHECK_NEAR(arm.coordLimits().x_max, 100.0, 1e-9);
        CHECK_NEAR(arm.coordLimits().z_min, 50.0, 1e-9);

        CHECK(!arm.setCoords({220.0, 0.0, 200.0, 0.0, 0.0, 0.0}));
        CHECK(arm.lastError().find("x=") != std::string::npos);
        CHECK(transport.armCoordsHistory("/set_coords").size() == before_oob);

        CHECK(arm.setCoords({80.0, 0.0, 220.0, 0.0, 0.0, 0.0}));
        CHECK(arm.lastError().empty());
        last_c = transport.lastArmCoords("/set_coords");
        CHECK_NEAR(last_c->x, 80.0, 1e-9);
        CHECK_NEAR(last_c->z, 220.0, 1e-9);

        // Non-finite coords are rejected without calling transport
        const std::size_t before_nan = transport.armCoordsHistory("/set_coords").size();
        CHECK(!arm.setCoords({10.0, std::numeric_limits<double>::infinity(), 100.0, 0.0, 0.0, 0.0}));
        CHECK(!arm.lastError().empty());
        CHECK(transport.armCoordsHistory("/set_coords").size() == before_nan);

        // getCoords returns std::nullopt until mock coords are configured
        CHECK(!arm.getCoords().has_value());
        transport.setMockArmCoords({142.5, -20.0, 215.0, -179.0, 1.5, -45.0});
        const auto cur_c = arm.getCoords();
        CHECK(cur_c.has_value());
        CHECK_NEAR(cur_c->x, 142.5, 1e-9);
        CHECK_NEAR(cur_c->y, -20.0, 1e-9);
        CHECK_NEAR(cur_c->z, 215.0, 1e-9);
        CHECK_NEAR(cur_c->rx, -179.0, 1e-9);
        CHECK_NEAR(cur_c->ry, 1.5, 1e-9);
        CHECK_NEAR(cur_c->rz, -45.0, 1e-9);

        // setJointPositionsDeg -> callArmSetAngles with clamping
        arm.setJointPositionsDeg({180.0, -180.0, 45.0, -30.0, 15.0, -190.0});
        auto last_a = transport.lastArmAnglesDeg("/set_angles");
        CHECK(last_a.has_value());
        CHECK_NEAR((*last_a)[0], 165.0, 1e-6);
        CHECK_NEAR((*last_a)[1], -165.0, 1e-6);
        CHECK_NEAR((*last_a)[2], 45.0, 1e-6);
        CHECK_NEAR((*last_a)[3], -30.0, 1e-6);
        CHECK_NEAR((*last_a)[4], 15.0, 1e-6);
        CHECK_NEAR((*last_a)[5], -175.0, 1e-6);

        // goHome resets all 6 joints to 0 deg via callArmSetAngles
        arm.goHome();
        last_a = transport.lastArmAnglesDeg("/set_angles");
        CHECK(last_a.has_value());
        for (std::size_t i = 0; i < 6; ++i) {
            CHECK_NEAR((*last_a)[i], 0.0, 1e-6);
        }

        // getJointPositionsDeg uses GetAngles when available, falling back to /joint_states
        transport.setMockArmAnglesDeg({10.0, -20.0, 30.0, -40.0, 50.0, -60.0});
        const auto live_a = arm.getJointPositionsDeg();
        CHECK(live_a.has_value());
        CHECK_NEAR((*live_a)[0], 10.0, 1e-9);
        CHECK_NEAR((*live_a)[5], -60.0, 1e-9);

        // openGripper / closeGripper / setGripper -> callArmSetGripper
        arm.openGripper();
        CHECK(transport.lastArmGripperOpen("/set_gripper").has_value());
        CHECK(*transport.lastArmGripperOpen("/set_gripper") == true);

        arm.closeGripper();
        CHECK(transport.lastArmGripperOpen("/set_gripper").has_value());
        CHECK(*transport.lastArmGripperOpen("/set_gripper") == false);

        arm.setGripper(0.10);
        CHECK(*transport.lastArmGripperOpen("/set_gripper") == true);
        arm.setGripper(-0.60);
        CHECK(*transport.lastArmGripperOpen("/set_gripper") == false);

        // Unavailable service returns false / nullopt, while JointState fallback still provides angles
        robot_sdk::JointState fallback_js;
        fallback_js.names = {
            "joint2_to_joint1", "joint3_to_joint2", "joint4_to_joint3",
            "joint5_to_joint4", "joint6_to_joint5", "joint6output_to_joint6",
            "gripper_controller"
        };
        constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
        fallback_js.positions = {
            15.0 * kDegToRad, -25.0 * kDegToRad, 35.0 * kDegToRad,
            -45.0 * kDegToRad, 55.0 * kDegToRad, -65.0 * kDegToRad, 0.0
        };
        transport.injectJointState("/joint_states", fallback_js);

        transport.setArmServiceAvailable(false);
        CHECK(!arm.setCoords({100.0, 0.0, 200.0, 0.0, 0.0, 0.0}));
        CHECK(!arm.getCoords().has_value());
        const auto fb_a = arm.getJointPositionsDeg();
        CHECK(fb_a.has_value());
        CHECK_NEAR((*fb_a)[0], 15.0, 1e-6);
        CHECK_NEAR((*fb_a)[5], -65.0, 1e-6);

        transport.setArmServiceAvailable(true);
        coords_count_before_destroy = transport.armCoordsHistory("/set_coords").size();
        arm.detach();
        CHECK(!arm.setCoords({50.0, 50.0, 200.0, 0.0, 0.0, 0.0}));
        CHECK(transport.armCoordsHistory("/set_coords").size() == coords_count_before_destroy);
    }

    // ~ArmModule() MUST NOT issue any service call on destruction (holds current position)
    CHECK(transport.armCoordsHistory("/set_coords").size() == coords_count_before_destroy);
}

void testStopAllAndSimulateShutdown() {
    std::cout << "[TEST] testStopAllAndSimulateShutdown\n";
    robot_sdk::MockTransport transport;
    int stop_a = 0;
    int stop_b = 0;

    const uint64_t id_a = transport.registerRobot([&]() { ++stop_a; });
    const uint64_t id_b = transport.registerRobot([&]() { ++stop_b; });
    CHECK(!transport.isShutdownRequested());

    transport.unregisterRobot(id_b);
    transport.requestStopAll();
    CHECK(transport.isShutdownRequested());
    CHECK(stop_a == 1);
    CHECK(stop_b == 0);

    robot_sdk::JointState reset_js;
    reset_js.names = {"joint2_to_joint1"};
    reset_js.positions = {0.5};
    transport.publishJointState("/joint_states", reset_js);
    transport.callArmSetCoords("/set_coords", {100.0, 0.0, 200.0, 0.0, 0.0, 0.0}, 30, robot_sdk::ArmMoveMode::Linear);
    transport.setMockArmCoords({100.0, 0.0, 200.0, 0.0, 0.0, 0.0});
    transport.setMockArmAnglesDeg({1.0, 2.0, 3.0, 4.0, 5.0, 6.0});
    transport.setArmServiceAvailable(false);
    transport.reset();
    CHECK(!transport.isShutdownRequested());
    CHECK(!transport.lastTwist("/cmd_vel").has_value());
    CHECK(!transport.lastJointState("/joint_states").has_value());
    CHECK(transport.jointStateHistory("/joint_states").empty());
    CHECK(!transport.lastArmCoords("/set_coords").has_value());
    CHECK(transport.armCoordsHistory("/set_coords").empty());
    CHECK(!transport.callArmGetCoords("/get_coords").has_value());
    CHECK(!transport.callArmGetAngles("/get_angles").has_value());
    CHECK(transport.callArmSetCoords("/set_coords", {10.0, 20.0, 200.0, 0.0, 0.0, 0.0}, 30, robot_sdk::ArmMoveMode::Linear));

    int stop_c = 0;
    transport.registerRobot([&]() { ++stop_c; });
    (void)id_a;
    transport.simulateShutdown();
    CHECK(transport.isShutdownRequested());
    CHECK(stop_c == 1);
}

} // namespace

int main() {
    testMockTransportPubSub();
    testSubscriptionHandleRaiiAndMove();
    testSensorModulesAndLidarMinRange();
    testArmModulePerJointScalar();
    testArmModuleJointStateAndSafety();
    testArmModuleServiceModeAndCoordLimits();
    testStopAllAndSimulateShutdown();

    std::cout << "\nSummary (test_transport_and_modules): "
              << (g_checks_run - g_checks_failed) << "/" << g_checks_run
              << " checks passed";
    if (g_checks_failed > 0) {
        std::cout << " (" << g_checks_failed << " FAILED)\n";
        return 1;
    }
    std::cout << "\n";
    return 0;
}
