/**
 * @file modules.cpp
 * @brief Composable sensor and manipulator module implementations.
 */

#include <robot_sdk/modules.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <mutex>
#include <sstream>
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

std::array<double, 6> ArmModule::buildAnglesDegLocked() const {
    std::array<double, 6> angles_deg{};
    for (std::size_t i = 0; i < 6; ++i) {
        const double clamped_rad =
            clampBounds(target_joints_rad_[i], config_.joint_min_rad[i], config_.joint_max_rad[i]);
        angles_deg[i] = clamped_rad * kRadToDeg;
    }
    return angles_deg;
}

std::optional<std::array<double, 6>> ArmModule::extractJointPositionsDegFromStateLocked() const {
    if (!latest_state_.has_value() || latest_state_->positions.size() < 6) {
        return std::nullopt;
    }
    const auto& state = *latest_state_;
    std::array<double, 6> angles_deg{};

    // Prefer matching by configured joint name when names are present.
    if (state.names.size() == state.positions.size()) {
        bool all_matched = true;
        for (std::size_t i = 0; i < 6; ++i) {
            auto it = std::find(state.names.begin(), state.names.end(), config_.joint_names[i]);
            if (it == state.names.end()) {
                all_matched = false;
                break;
            }
            const auto idx = static_cast<std::size_t>(std::distance(state.names.begin(), it));
            if (!std::isfinite(state.positions[idx])) {
                return std::nullopt;
            }
            angles_deg[i] = state.positions[idx] * kRadToDeg;
        }
        if (all_matched) {
            return angles_deg;
        }
    }

    for (std::size_t i = 0; i < 6; ++i) {
        if (!std::isfinite(state.positions[i])) {
            return std::nullopt;
        }
        angles_deg[i] = state.positions[i] * kRadToDeg;
    }
    return angles_deg;
}

void ArmModule::setJointPositions(const std::array<double, 6>& positions_rad) {
    ITransport* transport = nullptr;
    ArmCommandMode mode = ArmCommandMode::Service;
    std::string target_name;
    double timeout_sec = 2.0;
    int speed = 30;
    std::array<double, 6> angles_deg{};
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
        if (mode == ArmCommandMode::Service) {
            if (config_.set_angles_service.empty()) {
                return;
            }
            target_name = config_.set_angles_service;
            timeout_sec = config_.service_timeout_sec;
            speed = std::clamp(config_.default_speed, 1, 100);
            angles_deg = buildAnglesDegLocked();
        } else if (mode == ArmCommandMode::JointState) {
            if (config_.joint_cmd_topic.empty()) {
                return;
            }
            target_name = config_.joint_cmd_topic;
            js_msg = buildJointStateLocked();
        }
    }

    if (mode == ArmCommandMode::Service) {
        transport->callArmSetAngles(target_name, angles_deg, speed, timeout_sec);
    } else if (mode == ArmCommandMode::JointState) {
        transport->publishJointState(target_name, js_msg);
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
    ArmCommandMode mode = ArmCommandMode::Service;
    std::string target_name;
    double timeout_sec = 2.0;
    int speed = 30;
    std::array<double, 6> angles_deg{};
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
        if (mode == ArmCommandMode::Service) {
            target_name = config_.set_angles_service;
            if (target_name.empty()) {
                return;
            }
            timeout_sec = config_.service_timeout_sec;
            speed = std::clamp(config_.default_speed, 1, 100);
            angles_deg = buildAnglesDegLocked();
        } else if (mode == ArmCommandMode::JointState) {
            target_name = config_.joint_cmd_topic;
            if (target_name.empty()) {
                return;
            }
            js_msg = buildJointStateLocked();
        } else {
            target_name = config_.joint_cmd_topics[joint_index];
            if (target_name.empty()) {
                return;
            }
        }
    }

    if (mode == ArmCommandMode::Service) {
        transport->callArmSetAngles(target_name, angles_deg, speed, timeout_sec);
    } else if (mode == ArmCommandMode::JointState) {
        transport->publishJointState(target_name, js_msg);
    } else {
        transport->publishScalar(target_name, clamped);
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
    ArmCommandMode mode = ArmCommandMode::Service;
    std::string target_name;
    double timeout_sec = 2.0;
    bool open = false;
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
        if (mode == ArmCommandMode::Service) {
            target_name = config_.set_gripper_service;
            if (target_name.empty()) {
                return;
            }
            timeout_sec = config_.service_timeout_sec;
            const double lo = std::min(config_.gripper_min, config_.gripper_max);
            const double hi = std::max(config_.gripper_min, config_.gripper_max);
            open = (clamped >= 0.5 * (lo + hi));
        } else if (mode == ArmCommandMode::JointState) {
            target_name = config_.joint_cmd_topic;
            if (target_name.empty()) {
                return;
            }
            js_msg = buildJointStateLocked();
        } else {
            target_name = config_.gripper_cmd_topic;
            if (target_name.empty()) {
                return;
            }
        }
    }

    if (mode == ArmCommandMode::Service) {
        transport->callArmSetGripper(target_name, open, timeout_sec);
    } else if (mode == ArmCommandMode::JointState) {
        transport->publishJointState(target_name, js_msg);
    } else {
        transport->publishScalar(target_name, clamped);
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

namespace {

std::optional<std::string> validateCoordsWithLimits(
    const ArmCoords& coords,
    const ArmCoordLimits& limits) {
    if (!std::isfinite(coords.x) || !std::isfinite(coords.y) || !std::isfinite(coords.z) ||
        !std::isfinite(coords.rx) || !std::isfinite(coords.ry) || !std::isfinite(coords.rz)) {
        return std::string("Coordinates contain non-finite (NaN/Inf) values.");
    }

    auto check_axis = [](const char* name, double val, double a, double b, const char* unit)
        -> std::optional<std::string> {
        const double lo = std::min(a, b);
        const double hi = std::max(a, b);
        if (val < lo || val > hi) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(1)
                << name << "=" << val << " " << unit
                << " out of bounds [" << lo << ", " << hi << "] " << unit;
            return oss.str();
        }
        return std::nullopt;
    };

    if (auto err = check_axis("x", coords.x, limits.x_min, limits.x_max, "mm")) { return err; }
    if (auto err = check_axis("y", coords.y, limits.y_min, limits.y_max, "mm")) { return err; }
    if (auto err = check_axis("z", coords.z, limits.z_min, limits.z_max, "mm")) { return err; }
    if (auto err = check_axis("rx", coords.rx, limits.rx_min, limits.rx_max, "deg")) { return err; }
    if (auto err = check_axis("ry", coords.ry, limits.ry_min, limits.ry_max, "deg")) { return err; }
    if (auto err = check_axis("rz", coords.rz, limits.rz_min, limits.rz_max, "deg")) { return err; }

    if (limits.max_reach_mm > 0.0) {
        const double dist = limits.distanceFromShoulder(coords);
        if (dist > limits.max_reach_mm) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(1)
                << "Target exceeds arm spherical reach: distance from shoulder is "
                << dist << " mm (max " << limits.max_reach_mm << " mm)";
            return oss.str();
        }
    }
    return std::nullopt;
}

} // namespace

std::optional<std::string> ArmModule::validateCoords(const ArmCoords& coords) const {
    ArmCoordLimits limits;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        limits = config_.coord_limits;
    }
    return validateCoordsWithLimits(coords, limits);
}

bool ArmModule::isCoordsReachable(const ArmCoords& coords) const {
    return !validateCoords(coords).has_value();
}

std::string ArmModule::lastError() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_error_;
}

bool ArmModule::setCoords(
    const ArmCoords& coords,
    int speed,
    std::optional<ArmMoveMode> mode) {
    ITransport* transport = nullptr;
    std::string service;
    int clamped_speed = 30;
    ArmMoveMode active_mode = ArmMoveMode::Linear;
    double timeout_sec = 2.0;

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (auto err = validateCoordsWithLimits(coords, config_.coord_limits)) {
            last_error_ = *err;
            return false;
        }
        if (!transport_) {
            last_error_ = "ArmModule is not attached to a transport.";
            return false;
        }
        if (config_.command_mode != ArmCommandMode::Service) {
            last_error_ = "setCoords() is only supported in ArmCommandMode::Service.";
            return false;
        }
        if (config_.set_coords_service.empty()) {
            last_error_ = "set_coords_service is not configured.";
            return false;
        }
        transport = transport_;
        service = config_.set_coords_service;
        const int raw_speed = (speed <= 0) ? config_.default_speed : speed;
        clamped_speed = std::clamp(raw_speed, 1, 100);
        active_mode = mode.value_or(config_.default_move_mode);
        timeout_sec = config_.service_timeout_sec;
    }

    const bool ok = transport->callArmSetCoords(
        service, coords, clamped_speed, active_mode, timeout_sec);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        last_error_ = ok ? std::string{} : "SetCoords ROS 2 service call failed or timed out.";
    }
    return ok;
}

std::optional<ArmCoords> ArmModule::getCoords() const {
    ITransport* transport = nullptr;
    std::string service;
    double timeout_sec = 2.0;

    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!transport_ || config_.command_mode != ArmCommandMode::Service ||
            config_.get_coords_service.empty()) {
            return std::nullopt;
        }
        transport = transport_;
        service = config_.get_coords_service;
        timeout_sec = config_.service_timeout_sec;
    }

    return transport->callArmGetCoords(service, timeout_sec);
}

std::optional<std::array<double, 6>> ArmModule::getJointPositionsDeg() const {
    ITransport* transport = nullptr;
    ArmCommandMode mode = ArmCommandMode::Service;
    std::string service;
    double timeout_sec = 2.0;
    std::optional<std::array<double, 6>> fallback;

    {
        std::lock_guard<std::mutex> lock(mutex_);
        transport = transport_;
        mode = config_.command_mode;
        service = config_.get_angles_service;
        timeout_sec = config_.service_timeout_sec;
        fallback = extractJointPositionsDegFromStateLocked();
    }

    if (mode == ArmCommandMode::Service && transport && !service.empty()) {
        auto live = transport->callArmGetAngles(service, timeout_sec);
        if (live.has_value()) {
            return live;
        }
    }
    return fallback;
}

void ArmModule::setCoordLimits(const ArmCoordLimits& limits) {
    std::lock_guard<std::mutex> lock(mutex_);
    config_.coord_limits = limits;
}

ArmCoordLimits ArmModule::coordLimits() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return config_.coord_limits;
}

ArmCommandMode ArmModule::commandMode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return config_.command_mode;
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
