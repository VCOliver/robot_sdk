/**
 * @file modules.hpp
 * @brief Composable sensor and manipulator modules attachable to any IRobot.
 *
 * Modules follow Composition over Inheritance: any IRobot can dynamically
 * attach LidarModule, ImuModule, CameraModule, JointStateModule, ArmModule,
 * or user-defined SensorModule<T> subclasses without modifying robot classes.
 */

#pragma once

#include <array>
#include <cstddef>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

#include <robot_sdk/transport.hpp>
#include <robot_sdk/types.hpp>

namespace robot_sdk {

/**
 * @brief Base interface for composable sensor and actuator modules.
 */
class IModule {
public:
    /**
     * @brief Virtual destructor for polymorphic module cleanup.
     */
    virtual ~IModule() = default;

    /**
     * @brief Return the human-readable identifier of this module (e.g., "lidar", "arm").
     * @return Module name string.
     */
    virtual std::string name() const = 0;

    /**
     * @brief Attach this module to a transport to create its subscriptions/publishers.
     * @param transport Active ITransport instance.
     */
    virtual void attach(ITransport& transport) = 0;

    /**
     * @brief Detach this module from its transport and release active subscriptions.
     */
    virtual void detach() = 0;
};

/**
 * @brief Thread-safe header-only base template for read-only sensor modules.
 *
 * Supports both polling via latest()/hasData() and event-driven callbacks
 * via onUpdate(). User callbacks are copied under the mutex and invoked outside
 * the lock so callbacks can safely call robot->setVelocity() without deadlocking.
 *
 * @tparam T Domain data type stored by this sensor module (e.g., LaserScan).
 */
template <typename T>
class SensorModule : public IModule {
public:
    /**
     * @brief Construct a sensor module bound to a specific topic name.
     * @param topic Topic name to subscribe to when attach() is called.
     */
    explicit SensorModule(std::string topic)
        : topic_(std::move(topic)) {}

    /**
     * @brief Return a thread-safe copy of the most recently received sample.
     * @return Latest sample if at least one message arrived, otherwise std::nullopt.
     */
    std::optional<T> latest() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return latest_;
    }

    /**
     * @brief Check whether at least one sample has been received.
     * @return True if latest() contains a valid value, false otherwise.
     */
    bool hasData() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return latest_.has_value();
    }

    /**
     * @brief Register or replace a callback invoked whenever a new sample arrives.
     * @param callback Function receiving the new sample by const reference.
     */
    void onUpdate(std::function<void(const T&)> callback) {
        std::lock_guard<std::mutex> lock(mutex_);
        user_callback_ = std::move(callback);
    }

    /**
     * @brief Return the topic name configured for this sensor module.
     * @return Topic string.
     */
    const std::string& topic() const {
        return topic_;
    }

    /**
     * @brief Release the underlying subscription handle.
     */
    void detach() override {
        sub_.reset();
    }

protected:
    /**
     * @brief Store a newly arrived sample and notify the registered user callback.
     * @param sample Incoming sensor data sample.
     */
    void update(const T& sample) {
        std::function<void(const T&)> callback_copy;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            latest_ = sample;
            callback_copy = user_callback_;
        }
        if (callback_copy) {
            callback_copy(sample);
        }
    }

    std::string topic_;                         /**< Subscribed topic name. */
    SubscriptionHandle sub_;                    /**< RAII handle keeping the subscription alive. */
    mutable std::mutex mutex_;                  /**< Guards latest_ and user_callback_. */
    std::optional<T> latest_;                   /**< Most recent received sample. */
    std::function<void(const T&)> user_callback_; /**< Optional user update callback. */
};

/**
 * @brief 2D LiDAR or 360-degree sonar module subscribing to LaserScan messages.
 */
class LidarModule : public SensorModule<LaserScan> {
public:
    /**
     * @brief Construct a LidarModule on the given scan topic.
     * @param topic ROS 2 / transport scan topic (default "/scan").
     */
    explicit LidarModule(std::string topic = "/scan");

    /**
     * @brief Return the module name ("lidar").
     * @return "lidar".
     */
    std::string name() const override { return "lidar"; }

    /**
     * @brief Subscribe to LaserScan messages on the configured topic.
     * @param transport Active ITransport instance.
     */
    void attach(ITransport& transport) override;
};

/**
 * @brief Inertial Measurement Unit (IMU) module subscribing to ImuData messages.
 */
class ImuModule : public SensorModule<ImuData> {
public:
    /**
     * @brief Construct an ImuModule on the given IMU topic.
     * @param topic ROS 2 / transport IMU topic (default "/imu").
     */
    explicit ImuModule(std::string topic = "/imu");

    /**
     * @brief Return the module name ("imu").
     * @return "imu".
     */
    std::string name() const override { return "imu"; }

    /**
     * @brief Subscribe to ImuData messages on the configured topic.
     * @param transport Active ITransport instance.
     */
    void attach(ITransport& transport) override;
};

/**
 * @brief Camera module subscribing to raw ImageData frames.
 */
class CameraModule : public SensorModule<ImageData> {
public:
    /**
     * @brief Construct a CameraModule on the given image topic.
     * @param topic ROS 2 / transport image topic (default "/camera/color/image_raw").
     */
    explicit CameraModule(std::string topic = "/camera/color/image_raw");

    /**
     * @brief Return the module name ("camera").
     * @return "camera".
     */
    std::string name() const override { return "camera"; }

    /**
     * @brief Subscribe to ImageData frames on the configured topic.
     * @param transport Active ITransport instance.
     */
    void attach(ITransport& transport) override;
};

/**
 * @brief Generic joint state observer subscribing to JointState messages.
 */
class JointStateModule : public SensorModule<JointState> {
public:
    /**
     * @brief Construct a JointStateModule on the given joint states topic.
     * @param topic ROS 2 / transport joint states topic (default "/joint_states").
     */
    explicit JointStateModule(std::string topic = "/joint_states");

    /**
     * @brief Return the module name ("joint_states").
     * @return "joint_states".
     */
    std::string name() const override { return "joint_states"; }

    /**
     * @brief Subscribe to JointState messages on the configured topic.
     * @param transport Active ITransport instance.
     */
    void attach(ITransport& transport) override;
};

/**
 * @brief Command transport mode used by ArmModule.
 */
enum class ArmCommandMode {
    Service,        /**< Physical myCobot 280 M5 (`listen_real_service`): ROS 2 services (/set_coords, /set_angles, ...). */
    JointState,     /**< Physical myCobot 280 M5 (`slider_control`): publish 7-element JointState on joint_cmd_topic. */
    PerJointScalar  /**< Gazebo simulation: publish individual std_msgs/Float64 per joint and gripper. */
};

/**
 * @brief Configuration for the 6-DOF manipulator arm and adaptive gripper (myCobot 280 M5).
 *
 * Defaults target the physical myCobot 280 M5 on AgileX LIMO (`agx`) running
 * `mycobot_280 listen_real_service` (`ArmCommandMode::Service`), exposing
 * `/set_coords`, `/get_coords`, `/set_angles`, `/get_angles`, and `/set_gripper`.
 * Legacy slider control can select `ArmCommandMode::JointState`, and Gazebo
 * simulation (`limo_ppe`) uses `ArmConfig::fromPrefix("/arm/joint")` which
 * configures `ArmCommandMode::PerJointScalar`.
 */
struct ArmConfig {
    /** @brief Command transport mode (Service for physical listen_real_service, JointState for slider_control, PerJointScalar for Gazebo). */
    ArmCommandMode command_mode = ArmCommandMode::Service;
    /** @brief Service name for Cartesian pose commands (ArmCommandMode::Service). */
    std::string set_coords_service = "/set_coords";
    /** @brief Service name for reading current Cartesian pose (ArmCommandMode::Service). */
    std::string get_coords_service = "/get_coords";
    /** @brief Service name for joint angle commands in degrees (ArmCommandMode::Service). */
    std::string set_angles_service = "/set_angles";
    /** @brief Service name for reading current joint angles in degrees (ArmCommandMode::Service). */
    std::string get_angles_service = "/get_angles";
    /** @brief Service name for adaptive gripper open/close commands (ArmCommandMode::Service). */
    std::string set_gripper_service = "/set_gripper";
    /** @brief Default motion speed in [1, 100] used in ArmCommandMode::Service. */
    int default_speed = 30;
    /** @brief Default Cartesian interpolation mode (Linear or Angular) used in ArmCommandMode::Service. */
    ArmMoveMode default_move_mode = ArmMoveMode::Linear;
    /** @brief Timeout in seconds for arm service discovery and response in ArmCommandMode::Service. */
    double service_timeout_sec = 2.0;
    /** @brief Workspace safety bounds for Cartesian commands (myCobot 280 M5 defaults). */
    ArmCoordLimits coord_limits;
    /** @brief JointState command topic used in ArmCommandMode::JointState. */
    std::string joint_cmd_topic = "/joint_states";
    /** @brief Ordered joint names [J1..J6, gripper] published in ArmCommandMode::JointState. */
    std::array<std::string, 7> joint_names = {
        "joint2_to_joint1",
        "joint3_to_joint2",
        "joint4_to_joint3",
        "joint5_to_joint4",
        "joint6_to_joint5",
        "joint6output_to_joint6",
        "gripper_controller"
    };
    /** @brief Command topics for joints 1 through 6 in PerJointScalar mode (std_msgs/Float64). */
    std::array<std::string, 6> joint_cmd_topics = {
        "/arm/joint1/cmd_pos",
        "/arm/joint2/cmd_pos",
        "/arm/joint3/cmd_pos",
        "/arm/joint4/cmd_pos",
        "/arm/joint5/cmd_pos",
        "/arm/joint6/cmd_pos"
    };
    std::string gripper_cmd_topic = "/arm/gripper/cmd_pos"; /**< Gripper position command topic (PerJointScalar mode). */
    std::string joint_states_topic = "/joint_states";       /**< Joint state feedback subscription topic. */
    double gripper_min = -0.74;                             /**< Minimum closed gripper angle (rad). */
    double gripper_max = 0.15;                              /**< Maximum open gripper angle (rad). */
    double initial_gripper_rad = 0.0;                       /**< Initial tracked gripper angle (rad) before setGripper(). */
    /** @brief Minimum physical joint angles in radians (myCobot 280 M5: -165 deg J1-J5, -175 deg J6). */
    std::array<double, 6> joint_min_rad = {
        -2.8797932658, -2.8797932658, -2.8797932658,
        -2.8797932658, -2.8797932658, -3.0543261910
    };
    /** @brief Maximum physical joint angles in radians (myCobot 280 M5: +165 deg J1-J5, +175 deg J6). */
    std::array<double, 6> joint_max_rad = {
        2.8797932658, 2.8797932658, 2.8797932658,
        2.8797932658, 2.8797932658, 3.0543261910
    };

    /**
     * @brief Set minimum and maximum joint limits for all 6 joints in degrees.
     * @param min_deg Minimum joint angles in degrees for joints 1..6.
     * @param max_deg Maximum joint angles in degrees for joints 1..6.
     */
    void setJointLimitsDeg(const std::array<double, 6>& min_deg,
                           const std::array<double, 6>& max_deg);

    /**
     * @brief Set minimum and maximum joint limits for a single joint in degrees.
     * @param joint_index Zero-based joint index in [0, 5].
     * @param min_deg Minimum joint angle in degrees.
     * @param max_deg Maximum joint angle in degrees.
     */
    void setJointLimitDeg(std::size_t joint_index, double min_deg, double max_deg);

    /**
     * @brief Build a Gazebo PerJointScalar ArmConfig from a joint topic prefix (e.g., "/arm/joint").
     *
     * Sets `command_mode = ArmCommandMode::PerJointScalar` and generates
     * `"<joint_prefix>1/cmd_pos"` through `"<joint_prefix>6/cmd_pos"`.
     *
     * @param joint_prefix Prefix before the 1-based joint index.
     * @param gripper_topic Gripper position command topic.
     * @param joint_states_topic Joint state feedback topic.
     * @return Configured ArmConfig instance for PerJointScalar mode.
     */
    static ArmConfig fromPrefix(
        const std::string& joint_prefix,
        const std::string& gripper_topic = "/arm/gripper/cmd_pos",
        const std::string& joint_states_topic = "/joint_states") {
        ArmConfig cfg;
        cfg.command_mode = ArmCommandMode::PerJointScalar;
        for (std::size_t i = 0; i < 6; ++i) {
            cfg.joint_cmd_topics[i] = joint_prefix + std::to_string(i + 1) + "/cmd_pos";
        }
        cfg.gripper_cmd_topic = gripper_topic;
        cfg.joint_states_topic = joint_states_topic;
        return cfg;
    }
};

/**
 * @brief 6-DOF manipulator arm + adaptive gripper module.
 *
 * Supports physical myCobot 280 M5 via ROS 2 services (`ArmCommandMode::Service`,
 * enabling both Cartesian end-effector control and joint-space commands),
 * legacy slider JointState mode (`ArmCommandMode::JointState`), and Gazebo
 * simulation (`ArmCommandMode::PerJointScalar`). All coordinate, joint, and
 * gripper commands are safety-clamped, and neither `detach()` nor `~ArmModule()`
 * issues any motion command (the arm holds its current position on exit).
 */
class ArmModule : public IModule {
public:
    /**
     * @brief Construct an ArmModule with the specified topic, mode, and limit configuration.
     * @param config Command mode, topics, joint names, and safety limits.
     */
    explicit ArmModule(ArmConfig config = {});

    /**
     * @brief Destroy the ArmModule without publishing any motion command (holds current position).
     */
    ~ArmModule() override = default;

    /**
     * @brief Return the module name ("arm").
     * @return "arm".
     */
    std::string name() const override { return "arm"; }

    /**
     * @brief Bind this module to a transport and subscribe to joint states.
     * @param transport Active ITransport instance.
     */
    void attach(ITransport& transport) override;

    /**
     * @brief Unsubscribe from joint states and clear the transport pointer without commanding motion.
     */
    void detach() override;

    /**
     * @brief Command clamped target positions (in radians) for all 6 arm joints.
     * @param positions_rad Array of 6 joint target angles in radians.
     */
    void setJointPositions(const std::array<double, 6>& positions_rad);

    /**
     * @brief Command a clamped target position (in radians) for a single joint.
     * @param joint_index Zero-based joint index in [0, 5] (corresponding to joint1..joint6).
     * @param position_rad Target joint angle in radians.
     */
    void setJointPosition(std::size_t joint_index, double position_rad);

    /**
     * @brief Command clamped target positions (in degrees) for all 6 arm joints.
     * @param positions_deg Array of 6 joint target angles in degrees.
     */
    void setJointPositionsDeg(const std::array<double, 6>& positions_deg);

    /**
     * @brief Command a clamped target position (in degrees) for a single joint.
     * @param joint_index Zero-based joint index in [0, 5] (corresponding to joint1..joint6).
     * @param position_deg Target joint angle in degrees.
     */
    void setJointPositionDeg(std::size_t joint_index, double position_deg);

    /**
     * @brief Move all 6 arm joints to the upright home pose (0.0 rad, clamped to active limits), preserving gripper.
     */
    void goHome();

    /**
     * @brief Command the adaptive gripper position (clamped to [gripper_min, gripper_max]).
     * @param position_rad Desired gripper position in radians.
     */
    void setGripper(double position_rad);

    /**
     * @brief Open the adaptive gripper fully to `config().gripper_max`.
     */
    void openGripper();

    /**
     * @brief Close the adaptive gripper fully to `config().gripper_min`.
     */
    void closeGripper();

    /**
     * @brief Update runtime joint limits (in radians) for all 6 joints.
     * @param min_rad Minimum angles in radians for joints 1..6.
     * @param max_rad Maximum angles in radians for joints 1..6.
     */
    void setJointLimits(const std::array<double, 6>& min_rad,
                        const std::array<double, 6>& max_rad);

    /**
     * @brief Update runtime joint limits (in degrees) for all 6 joints.
     * @param min_deg Minimum angles in degrees for joints 1..6.
     * @param max_deg Maximum angles in degrees for joints 1..6.
     */
    void setJointLimitsDeg(const std::array<double, 6>& min_deg,
                           const std::array<double, 6>& max_deg);

    /**
     * @brief Update runtime joint limits (in degrees) for a single joint.
     * @param joint_index Zero-based joint index in [0, 5].
     * @param min_deg Minimum angle in degrees.
     * @param max_deg Maximum angle in degrees.
     */
    void setJointLimitDeg(std::size_t joint_index, double min_deg, double max_deg);

    /**
     * @brief Validate Cartesian coordinates against the active bounding box and spherical reach.
     *
     * Returns std::nullopt when @p coords is finite, inside ArmCoordLimits box bounds,
     * and within `max_reach_mm` of the shoulder. Otherwise returns a human-readable
     * explanation of why the target is out of bounds/reach.
     *
     * @param coords Candidate end-effector coordinates (mm and degrees).
     * @return std::nullopt if reachable, or a descriptive error message if rejected.
     */
    std::optional<std::string> validateCoords(const ArmCoords& coords) const;

    /**
     * @brief Check whether @p coords is within the active bounding box and spherical reach.
     * @param coords Candidate end-effector coordinates (mm and degrees).
     * @return True if valid and reachable, false otherwise.
     */
    bool isCoordsReachable(const ArmCoords& coords) const;

    /**
     * @brief Return the human-readable error message from the most recent setCoords() call.
     *
     * Empty string when the last setCoords() call succeeded.
     *
     * @return Error description from the last failed setCoords() call, or empty string.
     */
    std::string lastError() const;

    /**
     * @brief Command Cartesian end-effector coordinates (mm and degrees) in Service mode.
     *
     * Validates @p coords against the active ArmCoordLimits (box bounds and spherical reach).
     * If out of bounds/reach, rejects the command without sending anything to ROS 2,
     * records the reason in lastError(), and returns false.
     *
     * @param coords Target end-effector pose (x, y, z in mm; rx, ry, rz in deg).
     * @param speed Motion speed in [1, 100], or <= 0 to use `config().default_speed`.
     * @param mode Trajectory interpolation mode, or std::nullopt to use `config().default_move_mode`.
     * @return True if valid and the SetCoords service call succeeded, false otherwise.
     */
    bool setCoords(
        const ArmCoords& coords,
        int speed = -1,
        std::optional<ArmMoveMode> mode = std::nullopt);

    /**
     * @brief Query the current Cartesian end-effector pose via GetCoords in Service mode.
     * @return Current ArmCoords in mm/deg on success, otherwise std::nullopt.
     */
    std::optional<ArmCoords> getCoords() const;

    /**
     * @brief Query current joint angles in degrees via GetAngles (Service mode) or JointState fallback.
     * @return Array of 6 joint angles in degrees if available, otherwise std::nullopt.
     */
    std::optional<std::array<double, 6>> getJointPositionsDeg() const;

    /**
     * @brief Update runtime Cartesian workspace safety bounds.
     * @param limits New workspace limits for clamping Cartesian commands.
     */
    void setCoordLimits(const ArmCoordLimits& limits);

    /**
     * @brief Return the active Cartesian workspace safety bounds.
     * @return Current ArmCoordLimits copy.
     */
    ArmCoordLimits coordLimits() const;

    /**
     * @brief Return the active arm command transport mode.
     * @return Configured ArmCommandMode enum value.
     */
    ArmCommandMode commandMode() const;

    /**
     * @brief Return the last commanded target angles (in radians) for all 6 arm joints.
     * @return Array of 6 clamped joint target angles in radians.
     */
    std::array<double, 6> targetJointPositions() const;

    /**
     * @brief Return the last commanded target angles (in degrees) for all 6 arm joints.
     * @return Array of 6 clamped joint target angles in degrees.
     */
    std::array<double, 6> targetJointPositionsDeg() const;

    /**
     * @brief Return the last commanded target gripper angle (in radians).
     * @return Clamped gripper target angle in radians.
     */
    double targetGripperPosition() const;

    /**
     * @brief Return the most recently received JointState snapshot.
     * @return Latest JointState if available, otherwise std::nullopt.
     */
    std::optional<JointState> getJointStates() const;

    /**
     * @brief Return the active configuration of this arm module.
     * @return Const reference to ArmConfig.
     */
    const ArmConfig& config() const { return config_; }

private:
    JointState buildJointStateLocked() const;
    std::array<double, 6> buildAnglesDegLocked() const;
    std::optional<std::array<double, 6>> extractJointPositionsDegFromStateLocked() const;

    ArmConfig config_;
    ITransport* transport_ = nullptr;
    SubscriptionHandle sub_;
    mutable std::mutex mutex_;
    std::optional<JointState> latest_state_;
    std::array<double, 6> target_joints_rad_{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double target_gripper_rad_ = 0.0;
    std::string last_error_;
};

} // namespace robot_sdk
