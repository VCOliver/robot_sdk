/**
 * @file limo_robot.cpp
 * @brief AgileX LIMO robot adapter supporting DiffDrive and Ackermann modes.
 */

#include <robot_sdk/robot.hpp>

#include <algorithm>
#include <cmath>
#include <utility>

namespace robot_sdk {

namespace {

double sanitizeFinite(double value) {
    return std::isfinite(value) ? value : 0.0;
}

double clampSym(double value, double max_abs) {
    const double clean = sanitizeFinite(value);
    const double limit = std::max(0.0, sanitizeFinite(max_abs));
    return std::clamp(clean, -limit, limit);
}

} // namespace

LimoRobot::LimoRobot(std::shared_ptr<ITransport> transport, LimoConfig config)
    : IRobot(std::move(transport)),
      config_(std::move(config)),
      active_kinematics_(config_.kinematics) {
    registerSafeStop();

    if (!config_.odom_topic.empty()) {
        subscribeOdometryTopic(config_.odom_topic);
    }
    if (config_.auto_detect_kinematics && !config_.status_topic.empty() && transport_) {
        status_sub_ = transport_->subscribeLimoMotionMode(
            config_.status_topic,
            [this](KinematicsType mode) {
                active_kinematics_.store(mode, std::memory_order_release);
                kinematics_detected_.store(true, std::memory_order_release);
            });
    }
    if (!config_.scan_topic.empty()) {
        addModule<LidarModule>(config_.scan_topic);
    }
    if (!config_.imu_topic.empty()) {
        addModule<ImuModule>(config_.imu_topic);
    }
    if (!config_.camera_topic.empty()) {
        addModule<CameraModule>(config_.camera_topic);
    }
    if (config_.enable_arm) {
        switch (config_.arm_command_mode) {
            case ArmCommandMode::PerJointScalar:
                addModule<ArmModule>(ArmConfig::fromPrefix(
                    config_.arm_joint_prefix,
                    config_.arm_gripper_topic,
                    config_.joint_states_topic));
                break;
            case ArmCommandMode::JointState: {
                ArmConfig arm_cfg;
                arm_cfg.command_mode = ArmCommandMode::JointState;
                arm_cfg.joint_cmd_topic = config_.arm_joint_cmd_topic;
                arm_cfg.joint_states_topic = config_.joint_states_topic;
                addModule<ArmModule>(std::move(arm_cfg));
                break;
            }
            case ArmCommandMode::Service: {
                ArmConfig arm_cfg;
                arm_cfg.command_mode = ArmCommandMode::Service;
                arm_cfg.joint_states_topic = config_.joint_states_topic;
                addModule<ArmModule>(std::move(arm_cfg));
                break;
            }
        }
    }
}

LimoRobot::~LimoRobot() {
    // Unsubscribe from status updates before tearing down LimoRobot members.
    status_sub_.reset();

    // Unregister before stop() so concurrent requestStopAll() cannot call stop()
    // while derived teardown is in progress.
    if (stop_registration_id_ != 0 && transport_) {
        transport_->unregisterRobot(stop_registration_id_);
        stop_registration_id_ = 0;
    }
    stop();
}

void LimoRobot::setVelocity(const Twist& cmd) {
    if (!transport_ || config_.cmd_vel_topic.empty()) {
        return;
    }

    const KinematicsType active_mode = kinematics();

    Twist out;
    out.linear.x = clampSym(cmd.linear.x, config_.max_linear_speed);
    out.linear.y = (active_mode == KinematicsType::Holonomic3D)
        ? clampSym(cmd.linear.y, config_.max_linear_speed)
        : 0.0;
    out.linear.z = 0.0;
    out.angular.x = 0.0;
    out.angular.y = 0.0;
    out.angular.z = clampSym(cmd.angular.z, config_.max_angular_speed);

    // Ackermann steering requires non-zero linear velocity when turning.
    constexpr double kEps = 1e-4;
    if (active_mode == KinematicsType::Ackermann &&
        std::abs(out.angular.z) > kEps) {
        const double max_lin = std::max(0.0, sanitizeFinite(config_.max_linear_speed));
        const double min_lin = std::clamp(
            sanitizeFinite(config_.min_ackermann_linear_speed), 0.0, max_lin);
        if (min_lin > 0.0 && std::abs(out.linear.x) < min_lin) {
            out.linear.x = (out.linear.x < 0.0) ? -min_lin : min_lin;
        }
    }

    transport_->publishTwist(config_.cmd_vel_topic, out);
}

void LimoRobot::stop() {
    if (!transport_ || config_.cmd_vel_topic.empty()) {
        return;
    }
    transport_->publishTwist(config_.cmd_vel_topic, Twist{});
}

} // namespace robot_sdk
