/**
 * @file mock_transport.cpp
 * @brief Thread-safe in-memory ITransport test double implementation.
 */

#include <robot_sdk/transport.hpp>

#include <algorithm>
#include <cmath>
#include <mutex>
#include <utility>
#include <vector>

namespace robot_sdk {

namespace {

template <typename HistoryMap, typename ValueT>
void recordMessage(std::mutex& mutex, HistoryMap& history, const std::string& topic, const ValueT& value) {
    std::lock_guard<std::mutex> lock(mutex);
    history[topic].push_back(value);
}

template <typename HistoryMap, typename ValueT>
std::optional<ValueT> getLastMessage(std::mutex& mutex, const HistoryMap& history, const std::string& topic) {
    std::lock_guard<std::mutex> lock(mutex);
    auto it = history.find(topic);
    if (it == history.end() || it->second.empty()) {
        return std::nullopt;
    }
    return it->second.back();
}

template <typename HistoryMap, typename ValueT>
std::vector<ValueT> getMessageHistory(std::mutex& mutex, const HistoryMap& history, const std::string& topic) {
    std::lock_guard<std::mutex> lock(mutex);
    auto it = history.find(topic);
    if (it == history.end()) {
        return {};
    }
    return it->second;
}

template <typename SubVec, typename CallbackT>
SubscriptionHandle addSubscription(
    std::mutex& mutex,
    SubscriptionId& next_id,
    SubVec& subs,
    const std::string& topic,
    CallbackT callback) {
    SubscriptionId id = 0;
    {
        std::lock_guard<std::mutex> lock(mutex);
        id = next_id++;
        subs.push_back({id, topic, std::move(callback)});
    }

    return SubscriptionHandle(id, [&mutex, &subs, id]() {
        std::lock_guard<std::mutex> lock(mutex);
        subs.erase(
            std::remove_if(
                subs.begin(),
                subs.end(),
                [id](const auto& entry) { return entry.id == id; }),
            subs.end());
    });
}

template <typename SubVec, typename MsgT>
void dispatchInjected(std::mutex& mutex, const SubVec& subs, const std::string& topic, const MsgT& msg) {
    std::vector<std::function<void(const MsgT&)>> matching;
    {
        std::lock_guard<std::mutex> lock(mutex);
        for (const auto& entry : subs) {
            if (entry.topic == topic && entry.callback) {
                matching.push_back(entry.callback);
            }
        }
    }
    // Invoke callbacks outside the mutex so callbacks can publish or unsubscribe safely.
    for (const auto& cb : matching) {
        cb(msg);
    }
}

} // namespace

// -----------------------------------------------------------------------------
// Publishing
// -----------------------------------------------------------------------------

void MockTransport::publishTwist(const std::string& topic, const Twist& cmd) {
    recordMessage(mutex_, twist_history_, topic, cmd);
}

void MockTransport::publishScalar(const std::string& topic, double value) {
    recordMessage(mutex_, scalar_history_, topic, value);
}

void MockTransport::publishBool(const std::string& topic, bool value) {
    recordMessage(mutex_, bool_history_, topic, value);
}

void MockTransport::publishString(const std::string& topic, const std::string& value) {
    recordMessage(mutex_, string_history_, topic, value);
}

void MockTransport::publishVector3(const std::string& topic, const Vec3& value) {
    recordMessage(mutex_, vector3_history_, topic, value);
}

void MockTransport::publishJointState(const std::string& topic, const JointState& msg) {
    recordMessage(mutex_, joint_state_history_, topic, msg);
}

// -----------------------------------------------------------------------------
// Arm Service Calls
// -----------------------------------------------------------------------------

bool MockTransport::callArmSetCoords(
    const std::string& service,
    const ArmCoords& coords,
    int speed,
    ArmMoveMode mode,
    double timeout_sec) {
    (void)speed;
    (void)mode;
    (void)timeout_sec;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!arm_service_available_ || service.empty()) {
        return false;
    }
    arm_coords_history_[service].push_back(coords);
    return true;
}

std::optional<ArmCoords> MockTransport::callArmGetCoords(
    const std::string& service,
    double timeout_sec) {
    (void)timeout_sec;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!arm_service_available_ || service.empty() || !mock_arm_coords_.has_value()) {
        return std::nullopt;
    }
    const ArmCoords& c = *mock_arm_coords_;
    if (!std::isfinite(c.x) || !std::isfinite(c.y) || !std::isfinite(c.z) ||
        !std::isfinite(c.rx) || !std::isfinite(c.ry) || !std::isfinite(c.rz)) {
        return std::nullopt;
    }
    return c;
}

bool MockTransport::callArmSetAngles(
    const std::string& service,
    const std::array<double, 6>& angles_deg,
    int speed,
    double timeout_sec) {
    (void)speed;
    (void)timeout_sec;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!arm_service_available_ || service.empty()) {
        return false;
    }
    arm_angles_deg_history_[service].push_back(angles_deg);
    return true;
}

std::optional<std::array<double, 6>> MockTransport::callArmGetAngles(
    const std::string& service,
    double timeout_sec) {
    (void)timeout_sec;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!arm_service_available_ || service.empty() || !mock_arm_angles_deg_.has_value()) {
        return std::nullopt;
    }
    for (double a : *mock_arm_angles_deg_) {
        if (!std::isfinite(a)) {
            return std::nullopt;
        }
    }
    return mock_arm_angles_deg_;
}

bool MockTransport::callArmSetGripper(
    const std::string& service,
    bool open,
    double timeout_sec) {
    (void)timeout_sec;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!arm_service_available_ || service.empty()) {
        return false;
    }
    arm_gripper_history_[service].push_back(open);
    return true;
}

// -----------------------------------------------------------------------------
// Subscriptions
// -----------------------------------------------------------------------------

SubscriptionHandle MockTransport::subscribeOdometry(
    const std::string& topic,
    std::function<void(const Odometry&)> callback) {
    return addSubscription(mutex_, next_sub_id_, odom_subs_, topic, std::move(callback));
}

SubscriptionHandle MockTransport::subscribeLaserScan(
    const std::string& topic,
    std::function<void(const LaserScan&)> callback) {
    return addSubscription(mutex_, next_sub_id_, scan_subs_, topic, std::move(callback));
}

SubscriptionHandle MockTransport::subscribeImu(
    const std::string& topic,
    std::function<void(const ImuData&)> callback) {
    return addSubscription(mutex_, next_sub_id_, imu_subs_, topic, std::move(callback));
}

SubscriptionHandle MockTransport::subscribeImage(
    const std::string& topic,
    std::function<void(const ImageData&)> callback) {
    return addSubscription(mutex_, next_sub_id_, image_subs_, topic, std::move(callback));
}

SubscriptionHandle MockTransport::subscribeJointState(
    const std::string& topic,
    std::function<void(const JointState&)> callback) {
    return addSubscription(mutex_, next_sub_id_, joint_subs_, topic, std::move(callback));
}

SubscriptionHandle MockTransport::subscribeScalar(
    const std::string& topic,
    std::function<void(double)> callback) {
    std::function<void(const double&)> wrapped;
    if (callback) {
        wrapped = [cb = std::move(callback)](const double& value) { cb(value); };
    }
    return addSubscription(mutex_, next_sub_id_, scalar_subs_, topic, std::move(wrapped));
}

SubscriptionHandle MockTransport::subscribeLimoMotionMode(
    const std::string& topic,
    std::function<void(KinematicsType)> callback) {
    std::function<void(const KinematicsType&)> wrapped;
    if (callback) {
        wrapped = [cb = std::move(callback)](const KinematicsType& mode) { cb(mode); };
    }
    return addSubscription(mutex_, next_sub_id_, limo_mode_subs_, topic, std::move(wrapped));
}

// -----------------------------------------------------------------------------
// Robot Stop / Shutdown Coordination
// -----------------------------------------------------------------------------

uint64_t MockTransport::registerRobot(std::function<void()> stop_callback) {
    std::lock_guard<std::mutex> lock(mutex_);
    const uint64_t id = next_robot_id_++;
    stop_callbacks_.emplace(id, std::move(stop_callback));
    return id;
}

void MockTransport::unregisterRobot(uint64_t registration_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_callbacks_.erase(registration_id);
}

bool MockTransport::isShutdownRequested() const {
    return shutdown_requested_.load(std::memory_order_acquire);
}

void MockTransport::requestStopAll() {
    shutdown_requested_.store(true, std::memory_order_release);

    std::vector<std::pair<uint64_t, std::function<void()>>> callbacks;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        callbacks.assign(stop_callbacks_.begin(), stop_callbacks_.end());
    }
    std::sort(
        callbacks.begin(),
        callbacks.end(),
        [](const auto& a, const auto& b) { return a.first < b.first; });

    for (const auto& entry : callbacks) {
        if (entry.second) {
            entry.second();
        }
    }
}

// -----------------------------------------------------------------------------
// Test Injection & Inspection API
// -----------------------------------------------------------------------------

void MockTransport::injectOdometry(const std::string& topic, const Odometry& msg) {
    dispatchInjected(mutex_, odom_subs_, topic, msg);
}

void MockTransport::injectLaserScan(const std::string& topic, const LaserScan& msg) {
    dispatchInjected(mutex_, scan_subs_, topic, msg);
}

void MockTransport::injectImu(const std::string& topic, const ImuData& msg) {
    dispatchInjected(mutex_, imu_subs_, topic, msg);
}

void MockTransport::injectImage(const std::string& topic, const ImageData& msg) {
    dispatchInjected(mutex_, image_subs_, topic, msg);
}

void MockTransport::injectJointState(const std::string& topic, const JointState& msg) {
    dispatchInjected(mutex_, joint_subs_, topic, msg);
}

void MockTransport::injectScalar(const std::string& topic, double value) {
    dispatchInjected(mutex_, scalar_subs_, topic, value);
}

void MockTransport::injectLimoMotionMode(const std::string& topic, KinematicsType mode) {
    dispatchInjected(mutex_, limo_mode_subs_, topic, mode);
}

std::optional<Twist> MockTransport::lastTwist(const std::string& topic) const {
    return getLastMessage<decltype(twist_history_), Twist>(mutex_, twist_history_, topic);
}

std::vector<Twist> MockTransport::twistHistory(const std::string& topic) const {
    return getMessageHistory<decltype(twist_history_), Twist>(mutex_, twist_history_, topic);
}

std::optional<double> MockTransport::lastScalar(const std::string& topic) const {
    return getLastMessage<decltype(scalar_history_), double>(mutex_, scalar_history_, topic);
}

std::vector<double> MockTransport::scalarHistory(const std::string& topic) const {
    return getMessageHistory<decltype(scalar_history_), double>(mutex_, scalar_history_, topic);
}

std::optional<bool> MockTransport::lastBool(const std::string& topic) const {
    return getLastMessage<decltype(bool_history_), bool>(mutex_, bool_history_, topic);
}

std::optional<std::string> MockTransport::lastString(const std::string& topic) const {
    return getLastMessage<decltype(string_history_), std::string>(mutex_, string_history_, topic);
}

std::optional<Vec3> MockTransport::lastVector3(const std::string& topic) const {
    return getLastMessage<decltype(vector3_history_), Vec3>(mutex_, vector3_history_, topic);
}

std::optional<JointState> MockTransport::lastJointState(const std::string& topic) const {
    return getLastMessage<decltype(joint_state_history_), JointState>(mutex_, joint_state_history_, topic);
}

std::vector<JointState> MockTransport::jointStateHistory(const std::string& topic) const {
    return getMessageHistory<decltype(joint_state_history_), JointState>(mutex_, joint_state_history_, topic);
}

void MockTransport::setMockArmCoords(const ArmCoords& coords) {
    std::lock_guard<std::mutex> lock(mutex_);
    mock_arm_coords_ = coords;
}

void MockTransport::setMockArmAnglesDeg(const std::array<double, 6>& angles_deg) {
    std::lock_guard<std::mutex> lock(mutex_);
    mock_arm_angles_deg_ = angles_deg;
}

void MockTransport::setArmServiceAvailable(bool available) {
    std::lock_guard<std::mutex> lock(mutex_);
    arm_service_available_ = available;
}

std::optional<ArmCoords> MockTransport::lastArmCoords(const std::string& service) const {
    return getLastMessage<decltype(arm_coords_history_), ArmCoords>(mutex_, arm_coords_history_, service);
}

std::vector<ArmCoords> MockTransport::armCoordsHistory(const std::string& service) const {
    return getMessageHistory<decltype(arm_coords_history_), ArmCoords>(mutex_, arm_coords_history_, service);
}

std::optional<std::array<double, 6>> MockTransport::lastArmAnglesDeg(const std::string& service) const {
    return getLastMessage<decltype(arm_angles_deg_history_), std::array<double, 6>>(
        mutex_, arm_angles_deg_history_, service);
}

std::optional<bool> MockTransport::lastArmGripperOpen(const std::string& service) const {
    return getLastMessage<decltype(arm_gripper_history_), bool>(mutex_, arm_gripper_history_, service);
}

void MockTransport::simulateShutdown() {
    requestStopAll();
}

void MockTransport::reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    shutdown_requested_.store(false, std::memory_order_release);
    next_sub_id_ = 1;
    next_robot_id_ = 1;

    twist_history_.clear();
    scalar_history_.clear();
    bool_history_.clear();
    string_history_.clear();
    vector3_history_.clear();
    joint_state_history_.clear();

    arm_service_available_ = true;
    mock_arm_coords_.reset();
    mock_arm_angles_deg_.reset();
    arm_coords_history_.clear();
    arm_angles_deg_history_.clear();
    arm_gripper_history_.clear();

    odom_subs_.clear();
    scan_subs_.clear();
    imu_subs_.clear();
    image_subs_.clear();
    joint_subs_.clear();
    scalar_subs_.clear();
    limo_mode_subs_.clear();

    stop_callbacks_.clear();
}

} // namespace robot_sdk
