/**
 * @file robot_base.cpp
 * @brief Implementation of the IRobot base abstraction.
 */

#include <robot_sdk/robot.hpp>

#include <stdexcept>
#include <utility>

namespace robot_sdk {

IRobot::IRobot(std::shared_ptr<ITransport> transport)
    : transport_(std::move(transport)) {
    if (!transport_) {
        throw std::invalid_argument("IRobot requires a non-null ITransport");
    }
}

IRobot::~IRobot() {
    if (stop_registration_id_ != 0 && transport_) {
        transport_->unregisterRobot(stop_registration_id_);
        stop_registration_id_ = 0;
    }

    odom_sub_.reset();

    // Move modules out under the lock so detach() runs without holding modules_mutex_.
    std::unordered_map<std::type_index, std::unique_ptr<IModule>> modules_to_detach;
    {
        std::lock_guard<std::mutex> lock(modules_mutex_);
        modules_to_detach.swap(modules_);
    }
    for (auto& entry : modules_to_detach) {
        if (entry.second) {
            entry.second->detach();
        }
    }
}

std::optional<Odometry> IRobot::getOdometry() const {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    return latest_odom_;
}

std::optional<Pose3D> IRobot::getPose() const {
    const std::optional<Odometry> odom = getOdometry();
    if (!odom.has_value()) {
        return std::nullopt;
    }
    return odom->pose;
}

void IRobot::subscribeOdometryTopic(const std::string& odom_topic) {
    if (!transport_ || odom_topic.empty()) {
        odom_sub_.reset();
        return;
    }
    odom_sub_ = transport_->subscribeOdometry(
        odom_topic,
        [this](const Odometry& odom) {
            updateOdometry(odom);
        });
}

void IRobot::registerSafeStop() {
    if (!transport_ || stop_registration_id_ != 0) {
        return;
    }
    stop_registration_id_ = transport_->registerRobot([this]() {
        this->stop();
    });
}

void IRobot::updateOdometry(const Odometry& odom) {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    latest_odom_ = odom;
}

} // namespace robot_sdk
