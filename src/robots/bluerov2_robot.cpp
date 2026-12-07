/**
 * @file bluerov2_robot.cpp
 * @brief BlueROV2 6-DOF underwater vehicle adapter with verified thruster mixing.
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

BlueRov2Robot::BlueRov2Robot(std::shared_ptr<ITransport> transport, BlueRov2Config config)
    : IRobot(std::move(transport)), config_(std::move(config)) {
    for (std::size_t i = 0; i < thruster_topics_.size(); ++i) {
        thruster_topics_[i] = config_.thruster_prefix + std::to_string(i + 1);
    }

    registerSafeStop();

    if (!config_.odom_topic.empty()) {
        subscribeOdometryTopic(config_.odom_topic);
    }
    if (!config_.sonar_topic.empty()) {
        addModule<LidarModule>(config_.sonar_topic);
    }
    if (!config_.imu_topic.empty()) {
        addModule<ImuModule>(config_.imu_topic);
    }
    if (!config_.image_topic.empty()) {
        addModule<CameraModule>(config_.image_topic);
    }
    if (!config_.joint_states_topic.empty()) {
        addModule<JointStateModule>(config_.joint_states_topic);
    }
}

BlueRov2Robot::~BlueRov2Robot() {
    if (stop_registration_id_ != 0 && transport_) {
        transport_->unregisterRobot(stop_registration_id_);
        stop_registration_id_ = 0;
    }
    stop();
}

void BlueRov2Robot::setVelocity(const Twist& cmd) {
    const double vx = clampSym(cmd.linear.x, config_.max_linear_speed);
    const double vy = clampSym(cmd.linear.y, config_.max_linear_speed);
    const double vz = clampSym(cmd.linear.z, config_.max_linear_speed);
    const double wz = clampSym(cmd.angular.z, config_.max_angular_speed);

    const double surge = vx * sanitizeFinite(config_.surge_gain_n);
    const double sway  = vy * sanitizeFinite(config_.sway_gain_n);
    const double heave = vz * sanitizeFinite(config_.heave_gain_n);
    const double yaw   = wz * sanitizeFinite(config_.yaw_gain_n);

    // Verified BlueROV2 thruster mixing matrix (thrusters.xacro):
    //   +vx (surge): t1=-1, t2=-1, t3=-1, t4=-1
    //   +vy (sway):  t1=-1, t2=+1, t3=+1, t4=-1
    //   +wz (yaw):   t1=-1, t2=+1, t3=-1, t4=+1
    //   +vz (heave): t5=+1, t6=-1
    const std::array<double, 6> thrusts = {
        -surge - sway - yaw,
        -surge + sway + yaw,
        -surge + sway - yaw,
        -surge - sway + yaw,
        heave,
        -heave
    };

    setThrusters(thrusts);
}

void BlueRov2Robot::stop() {
    setThrusters({0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
}

void BlueRov2Robot::setThrusters(const std::array<double, 6>& thrusts_n) {
    if (!transport_) {
        return;
    }
    for (std::size_t i = 0; i < thrusts_n.size(); ++i) {
        if (!thruster_topics_[i].empty()) {
            transport_->publishScalar(
                thruster_topics_[i],
                clampSym(thrusts_n[i], config_.max_thrust_n));
        }
    }
}

void BlueRov2Robot::setCameraTilt(double radians) {
    if (!transport_ || config_.tilt_topic.empty()) {
        return;
    }
    const double clean = sanitizeFinite(radians);
    const double lo = std::min(config_.tilt_min_rad, config_.tilt_max_rad);
    const double hi = std::max(config_.tilt_min_rad, config_.tilt_max_rad);
    transport_->publishScalar(config_.tilt_topic, std::clamp(clean, lo, hi));
}

} // namespace robot_sdk
