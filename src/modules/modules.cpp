/**
 * @file modules.cpp
 * @brief Composable sensor and manipulator module implementations.
 */

#include <robot_sdk/modules.hpp>

#include <algorithm>
#include <cmath>
#include <mutex>
#include <utility>

namespace robot_sdk {

// -----------------------------------------------------------------------------
// Sensor Modules
// -----------------------------------------------------------------------------

LidarModule::LidarModule(std::string topic)
    : SensorModule<LaserScan>(std::move(topic)) {}

void LidarModule::attach(ITransport& transport) {
    detach();
    if (topic_.empty()) {
        return;
    }
    sub_ = transport.subscribeLaserScan(
        topic_,
        [this](const LaserScan& scan) { update(scan); });
}

ImuModule::ImuModule(std::string topic)
    : SensorModule<ImuData>(std::move(topic)) {}

void ImuModule::attach(ITransport& transport) {
    detach();
    if (topic_.empty()) {
        return;
    }
    sub_ = transport.subscribeImu(
        topic_,
        [this](const ImuData& imu) { update(imu); });
}

CameraModule::CameraModule(std::string topic)
    : SensorModule<ImageData>(std::move(topic)) {}

void CameraModule::attach(ITransport& transport) {
    detach();
    if (topic_.empty()) {
        return;
    }
    sub_ = transport.subscribeImage(
        topic_,
        [this](const ImageData& image) { update(image); });
}

JointStateModule::JointStateModule(std::string topic)
    : SensorModule<JointState>(std::move(topic)) {}

void JointStateModule::attach(ITransport& transport) {
    detach();
    if (topic_.empty()) {
        return;
    }
    sub_ = transport.subscribeJointState(
        topic_,
        [this](const JointState& state) { update(state); });
}

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

double clampBounds(double value, double bound_a, double bound_b) {
    const double lo = std::min(bound_a, bound_b);
    const double hi = std::max(bound_a, bound_b);
    return std::clamp(value, lo, hi);
}

void applyJointLimit(ArmConfig& cfg, std::size_t index, double min_rad, double max_rad) {
    if (index >= 6 || !std::isfinite(min_rad) || !std::isfinite(max_rad)) {
        return;
    }
    cfg.joint_min_rad[index] = std::min(min_rad, max_rad);
    cfg.joint_max_rad[index] = std::max(min_rad, max_rad);
}

double sanitizeGripperInit(const ArmConfig& cfg) {
    const double raw = std::isfinite(cfg.initial_gripper_rad) ? cfg.initial_gripper_rad : 0.0;
    return clampBounds(raw, cfg.gripper_min, cfg.gripper_max);
}

} // namespace

// -----------------------------------------------------------------------------
// ArmConfig
// -----------------------------------------------------------------------------

void ArmConfig::setJointLimitsDeg(const std::array<double, 6>& min_deg,
                                  const std::array<double, 6>& max_deg) {
    for (std::size_t i = 0; i < 6; ++i) {
        setJointLimitDeg(i, min_deg[i], max_deg[i]);
    }
}

void ArmConfig::setJointLimitDeg(std::size_t joint_index, double min_deg, double max_deg) {
    applyJointLimit(*this, joint_index, min_deg * kDegToRad, max_deg * kDegToRad);
}

// -----------------------------------------------------------------------------
// ArmModule
// -----------------------------------------------------------------------------

ArmModule::ArmModule(ArmConfig config)
    : config_(std::move(config)),
      target_gripper_rad_(sanitizeGripperInit(config_)) {}

void ArmModule::attach(ITransport& transport) {
    detach();

    {
        std::lock_guard<std::mutex> lock(mutex_);
        transport_ = &transport;
    }

    if (!config_.joint_states_topic.empty()) {
        sub_ = transport.subscribeJointState(
            config_.joint_states_topic,
            [this](const JointState& state) {
                std::lock_guard<std::mutex> lock(mutex_);
                latest_state_ = state;
            });
    }
}

void ArmModule::detach() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        transport_ = nullptr;
    }
    sub_.reset();
}

JointState ArmModule::buildJointStateLocked() const {
    JointState msg;
    msg.names.assign(config_.joint_names.begin(), config_.joint_names.end());
    msg.positions.reserve(7);
    for (std::size_t i = 0; i < 6; ++i) {
        msg.positions.push_back(
            clampBounds(target_joints_rad_[i], config_.joint_min_rad[i], config_.joint_max_rad[i]));
    }
    msg.positions.push_back(
        clampBounds(target_gripper_rad_, config_.gripper_min, config_.gripper_max));
    return msg;
}

void ArmModule::setJointPositions(const std::array<double, 6>& positions_rad) {
    ITransport* transport = nullptr;
    ArmCommandMode mode = ArmCommandMode::JointState;
    std::string joint_cmd_topic;
    JointState js_msg;
    std::array<std::pair<std::string, double>, 6> scalar_cmds;
    std::size_t scalar_count = 0;

    {
        std::lock_guard<std::mutex> lock(mutex_);
        transport = transport_;
        if (!transport) {
            return;
        }
        bool any_finite = false;
        for (std::size_t i = 0; i < 6; ++i) {
            if (!std::isfinite(positions_rad[i])) {
                continue;
            }
            any_finite = true;
            const double clamped =
                clampBounds(positions_rad[i], config_.joint_min_rad[i], config_.joint_max_rad[i]);
            target_joints_rad_[i] = clamped;
            if (config_.command_mode == ArmCommandMode::PerJointScalar &&
                !config_.joint_cmd_topics[i].empty()) {
                scalar_cmds[scalar_count++] = {config_.joint_cmd_topics[i], clamped};
            }
        }
        if (!any_finite) {
            return;
        }
        mode = config_.command_mode;
        if (mode == ArmCommandMode::JointState) {
            if (config_.joint_cmd_topic.empty()) {
                return;
            }
            joint_cmd_topic = config_.joint_cmd_topic;
            js_msg = buildJointStateLocked();
        }
    }

    if (mode == ArmCommandMode::JointState) {
        transport->publishJointState(joint_cmd_topic, js_msg);
    } else {
        for (std::size_t i = 0; i < scalar_count; ++i) {
            transport->publishScalar(scalar_cmds[i].first, scalar_cmds[i].second);
        }
    }
}

void ArmModule::setJointPosition(std::size_t joint_index, double position_rad) {
    if (joint_index >= 6 || !std::isfinite(position_rad)) {
        return;
    }

    ITransport* transport = nullptr;
    ArmCommandMode mode = ArmCommandMode::JointState;
    std::string topic;
    JointState js_msg;
    double clamped = 0.0;

    {
        std::lock_guard<std::mutex> lock(mutex_);
        transport = transport_;
        if (!transport) {
            return;
        }
        clamped = clampBounds(
            position_rad, config_.joint_min_rad[joint_index], config_.joint_max_rad[joint_index]);
        target_joints_rad_[joint_index] = clamped;
        mode = config_.command_mode;
        if (mode == ArmCommandMode::JointState) {
            topic = config_.joint_cmd_topic;
            if (topic.empty()) {
                return;
            }
            js_msg = buildJointStateLocked();
        } else {
            topic = config_.joint_cmd_topics[joint_index];
            if (topic.empty()) {
                return;
            }
        }
    }

    if (mode == ArmCommandMode::JointState) {
        transport->publishJointState(topic, js_msg);
    } else {
        transport->publishScalar(topic, clamped);
    }
}

void ArmModule::setJointPositionsDeg(const std::array<double, 6>& positions_deg) {
    std::array<double, 6> rad{};
    for (std::size_t i = 0; i < 6; ++i) {
        rad[i] = positions_deg[i] * kDegToRad;
    }
    setJointPositions(rad);
}

void ArmModule::setJointPositionDeg(std::size_t joint_index, double position_deg) {
    setJointPosition(joint_index, position_deg * kDegToRad);
}

void ArmModule::goHome() {
    setJointPositions({0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
}

void ArmModule::setGripper(double position_rad) {
    if (!std::isfinite(position_rad)) {
        return;
    }

    ITransport* transport = nullptr;
    ArmCommandMode mode = ArmCommandMode::JointState;
    std::string topic;
    JointState js_msg;
    double clamped = 0.0;

    {
        std::lock_guard<std::mutex> lock(mutex_);
        transport = transport_;
        if (!transport) {
            return;
        }
        clamped = clampBounds(position_rad, config_.gripper_min, config_.gripper_max);
        target_gripper_rad_ = clamped;
        mode = config_.command_mode;
        if (mode == ArmCommandMode::JointState) {
            topic = config_.joint_cmd_topic;
            if (topic.empty()) {
                return;
            }
            js_msg = buildJointStateLocked();
        } else {
            topic = config_.gripper_cmd_topic;
            if (topic.empty()) {
                return;
            }
        }
    }

    if (mode == ArmCommandMode::JointState) {
        transport->publishJointState(topic, js_msg);
    } else {
        transport->publishScalar(topic, clamped);
    }
}

void ArmModule::openGripper() {
    double max_pos = 0.0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        max_pos = std::max(config_.gripper_min, config_.gripper_max);
    }
    setGripper(max_pos);
}

void ArmModule::closeGripper() {
    double min_pos = 0.0;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        min_pos = std::min(config_.gripper_min, config_.gripper_max);
    }
    setGripper(min_pos);
}

void ArmModule::setJointLimits(const std::array<double, 6>& min_rad,
                               const std::array<double, 6>& max_rad) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t i = 0; i < 6; ++i) {
        applyJointLimit(config_, i, min_rad[i], max_rad[i]);
    }
}

void ArmModule::setJointLimitsDeg(const std::array<double, 6>& min_deg,
                                  const std::array<double, 6>& max_deg) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t i = 0; i < 6; ++i) {
        applyJointLimit(config_, i, min_deg[i] * kDegToRad, max_deg[i] * kDegToRad);
    }
}

void ArmModule::setJointLimitDeg(std::size_t joint_index, double min_deg, double max_deg) {
    std::lock_guard<std::mutex> lock(mutex_);
    applyJointLimit(config_, joint_index, min_deg * kDegToRad, max_deg * kDegToRad);
}

std::array<double, 6> ArmModule::targetJointPositions() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return target_joints_rad_;
}

std::array<double, 6> ArmModule::targetJointPositionsDeg() const {
    std::lock_guard<std::mutex> lock(mutex_);
    std::array<double, 6> deg{};
    for (std::size_t i = 0; i < 6; ++i) {
        deg[i] = target_joints_rad_[i] * kRadToDeg;
    }
    return deg;
}

double ArmModule::targetGripperPosition() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return target_gripper_rad_;
}

std::optional<JointState> ArmModule::getJointStates() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return latest_state_;
}

} // namespace robot_sdk
