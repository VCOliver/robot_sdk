/**
 * @file robot_factory.cpp
 * @brief Implementation of the extensible RobotFactory singleton registry.
 */

#include <robot_sdk/robot_factory.hpp>

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace robot_sdk {

RobotFactory::RobotFactory() {
    creators_.emplace("limo", [](std::shared_ptr<ITransport> transport) {
        return createLimo(std::move(transport), LimoConfig{});
    });

    creators_.emplace("limo_sim", [](std::shared_ptr<ITransport> transport) {
        LimoConfig cfg;
        cfg.odom_topic = "/odom";
        return createLimo(std::move(transport), cfg);
    });

    creators_.emplace("bluerov2", [](std::shared_ptr<ITransport> transport) {
        return createBlueRov2(std::move(transport), BlueRov2Config{});
    });

    creators_.emplace("generic", [](std::shared_ptr<ITransport> transport) {
        return createGeneric(std::move(transport), GenericRobotConfig{});
    });
}

RobotFactory& RobotFactory::instance() {
    static RobotFactory factory;
    return factory;
}

std::unique_ptr<LimoRobot> RobotFactory::createLimo(
    std::shared_ptr<ITransport> transport,
    const LimoConfig& config) {
    return std::make_unique<LimoRobot>(std::move(transport), config);
}

std::unique_ptr<BlueRov2Robot> RobotFactory::createBlueRov2(
    std::shared_ptr<ITransport> transport,
    const BlueRov2Config& config) {
    return std::make_unique<BlueRov2Robot>(std::move(transport), config);
}

std::unique_ptr<GenericRobot> RobotFactory::createGeneric(
    std::shared_ptr<ITransport> transport,
    const GenericRobotConfig& config) {
    return std::make_unique<GenericRobot>(std::move(transport), config);
}

void RobotFactory::registerRobot(const std::string& type_name, Creator creator) {
    if (type_name.empty()) {
        throw std::invalid_argument("RobotFactory::registerRobot requires a non-empty type_name");
    }
    if (!creator) {
        throw std::invalid_argument("RobotFactory::registerRobot requires a valid creator");
    }
    std::lock_guard<std::mutex> lock(mutex_);
    creators_[type_name] = std::move(creator);
}

std::unique_ptr<IRobot> RobotFactory::create(
    const std::string& type_name,
    std::shared_ptr<ITransport> transport) const {
    Creator creator;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = creators_.find(type_name);
        if (it == creators_.end()) {
            return nullptr;
        }
        creator = it->second;
    }
    return creator(std::move(transport));
}

std::vector<std::string> RobotFactory::registeredTypes() const {
    std::vector<std::string> types;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        types.reserve(creators_.size());
        for (const auto& entry : creators_) {
            types.push_back(entry.first);
        }
    }
    std::sort(types.begin(), types.end());
    return types;
}

} // namespace robot_sdk
