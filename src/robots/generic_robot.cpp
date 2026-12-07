/**
 * @file generic_robot.cpp
 * @brief Config-driven generic Twist + Odometry robot adapter.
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

GenericRobot::GenericRobot(std::shared_ptr<ITransport> transport, GenericRobotConfig config)
    : IRobot(std::move(transport)), config_(std::move(config)) {
    registerSafeStop();

    if (!config_.odom_topic.empty()) {
        subscribeOdometryTopic(config_.odom_topic);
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
}

GenericRobot::~GenericRobot() {
    if (stop_registration_id_ != 0 && transport_) {
        transport_->unregisterRobot(stop_registration_id_);
        stop_registration_id_ = 0;
    }
    stop();
}

void GenericRobot::setVelocity(const Twist& cmd) {
    if (!transport_ || config_.cmd_vel_topic.empty()) {
        return;
    }

    Twist out;
    out.linear.x = clampSym(cmd.linear.x, config_.max_linear_speed);
    if (config_.kinematics == KinematicsType::Holonomic3D) {
        out.linear.y = clampSym(cmd.linear.y, config_.max_linear_speed);
        out.linear.z = clampSym(cmd.linear.z, config_.max_linear_speed);
    } else {
        out.linear.y = 0.0;
        out.linear.z = 0.0;
    }
    out.angular.x = 0.0;
    out.angular.y = 0.0;
    out.angular.z = clampSym(cmd.angular.z, config_.max_angular_speed);

    transport_->publishTwist(config_.cmd_vel_topic, out);
}

void GenericRobot::stop() {
    if (!transport_ || config_.cmd_vel_topic.empty()) {
        return;
    }
    transport_->publishTwist(config_.cmd_vel_topic, Twist{});
}

} // namespace robot_sdk
