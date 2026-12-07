/**
 * @file robot_factory.hpp
 * @brief Extensible factory and singleton registry for creating IRobot instances.
 *
 * Provides typed convenience helpers (createLimo, createBlueRov2, createGeneric)
 * as well as string-based runtime registration so external applications can plug
 * in custom IRobot subclasses without modifying robot_sdk.
 */

#pragma once

#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <robot_sdk/robot.hpp>

namespace robot_sdk {

/**
 * @brief Factory for instantiating built-in and user-registered IRobot types.
 *
 * Pre-registered type names in `instance()`:
 * - `"limo"`: Physical AgileX LIMO (`odom_topic = "/wheel/odom"`).
 * - `"limo_sim"`: Gazebo AgileX LIMO (`odom_topic = "/odom"`).
 * - `"bluerov2"`: BlueROV2 6-DOF underwater vehicle (`"/bluerov2/odom"`).
 * - `"generic"`: Default GenericRobot (`"/cmd_vel"`, `"/odom"`).
 */
class RobotFactory {
public:
    /**
     * @brief Creator function signature accepting a shared ITransport and returning an IRobot.
     */
    using Creator = std::function<std::unique_ptr<IRobot>(std::shared_ptr<ITransport>)>;

    /**
     * @brief Access the process-wide singleton RobotFactory registry.
     * @return Reference to the singleton RobotFactory instance.
     */
    static RobotFactory& instance();

    /**
     * @brief Create a LimoRobot with the specified configuration.
     * @param transport Shared transport adapter.
     * @param config LIMO topic, kinematics, and module configuration.
     * @return Owning unique_ptr to the constructed LimoRobot.
     */
    static std::unique_ptr<LimoRobot> createLimo(
        std::shared_ptr<ITransport> transport,
        const LimoConfig& config = {});

    /**
     * @brief Create a BlueRov2Robot with the specified configuration.
     * @param transport Shared transport adapter.
     * @param config BlueROV2 topic prefixes, thrust limits, and sensor configuration.
     * @return Owning unique_ptr to the constructed BlueRov2Robot.
     */
    static std::unique_ptr<BlueRov2Robot> createBlueRov2(
        std::shared_ptr<ITransport> transport,
        const BlueRov2Config& config = {});

    /**
     * @brief Create a GenericRobot with the specified configuration.
     * @param transport Shared transport adapter.
     * @param config Generic robot name, topics, and velocity clamp configuration.
     * @return Owning unique_ptr to the constructed GenericRobot.
     */
    static std::unique_ptr<GenericRobot> createGeneric(
        std::shared_ptr<ITransport> transport,
        const GenericRobotConfig& config = {});

    /**
     * @brief Register or override a robot creator under a string type name.
     * @param type_name Unique robot type identifier (e.g., "quadruped").
     * @param creator Factory callback constructing the custom IRobot subclass.
     */
    void registerRobot(const std::string& type_name, Creator creator);

    /**
     * @brief Instantiate a registered robot by type name.
     * @param type_name Registered robot type identifier (e.g., "limo", "bluerov2").
     * @param transport Shared transport adapter passed to the creator.
     * @return Owning unique_ptr to the created IRobot, or nullptr if unknown.
     */
    std::unique_ptr<IRobot> create(
        const std::string& type_name,
        std::shared_ptr<ITransport> transport) const;

    /**
     * @brief List all currently registered robot type names.
     * @return Vector of registered type identifier strings.
     */
    std::vector<std::string> registeredTypes() const;

private:
    RobotFactory();

    mutable std::mutex mutex_;
    std::unordered_map<std::string, Creator> creators_;
};

} // namespace robot_sdk
