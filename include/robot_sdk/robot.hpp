/**
 * @file robot.hpp
 * @brief Robot base abstraction (IRobot) and built-in robot implementations.
 *
 * Defines IRobot along with LimoRobot (AgileX LIMO), BlueRov2Robot (BlueROV2
 * 6-DOF underwater vehicle), and GenericRobot (zero-boilerplate Twist robot).
 */

#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <type_traits>
#include <typeindex>
#include <unordered_map>
#include <utility>

#include <robot_sdk/modules.hpp>
#include <robot_sdk/transport.hpp>
#include <robot_sdk/types.hpp>

namespace robot_sdk {

/**
 * @brief Configuration for AgileX LIMO (physical Foxy hardware or Gazebo simulation).
 *
 * Defaults match the physical AgileX LIMO (`agx`) where wheel odometry is
 * published on "/wheel/odom". For Gazebo simulation (`limo_ppe`), override
 * `odom_topic` to `"/odom"`.
 */
struct LimoConfig {
    std::string odom_topic = "/wheel/odom";            /**< Odometry topic (physical default: "/wheel/odom"). */
    std::string cmd_vel_topic = "/cmd_vel";            /**< Velocity command topic. */
    std::string scan_topic = "/scan";                  /**< 2D LiDAR scan topic (empty disables LidarModule). */
    std::string imu_topic = "/imu";                    /**< IMU topic (empty disables ImuModule). */
    std::string camera_topic = "";                     /**< Camera topic (empty disables CameraModule). */
    bool enable_arm = true;                            /**< Attach ArmModule by default (set false to disable). */
    ArmCommandMode arm_command_mode = ArmCommandMode::Service; /**< Arm command mode (Service for physical listen_real_service, JointState for slider_control, PerJointScalar for Gazebo). */
    std::string arm_joint_cmd_topic = "/joint_states"; /**< Arm JointState command topic (used in ArmCommandMode::JointState). */
    std::string arm_joint_prefix = "/arm/joint";       /**< Arm joint command prefix in PerJointScalar mode ("<prefix>1..6/cmd_pos"). */
    std::string arm_gripper_topic = "/arm/gripper/cmd_pos"; /**< Adaptive gripper command topic in PerJointScalar mode. */
    std::string joint_states_topic = "/joint_states";  /**< Joint state feedback topic. */
    std::string status_topic = "/limo_status";         /**< Chassis status topic for auto-detecting steering mode. */
    bool auto_detect_kinematics = true;                /**< Auto-update kinematics() from status_topic when available. */
    KinematicsType kinematics = KinematicsType::DiffDrive; /**< Initial/fallback chassis kinematic mode. */
    double max_linear_speed = 0.5;                     /**< Safety linear velocity clamp (m/s). */
    double max_angular_speed = 1.0;                    /**< Safety angular velocity clamp (rad/s). */
    double min_ackermann_linear_speed = 0.20;          /**< Minimum linear speed (m/s) when turning in Ackermann mode. */
};

/**
 * @brief Configuration for the BlueROV2 6-DOF underwater ROV (`bluerov2_ppe`).
 */
struct BlueRov2Config {
    std::string odom_topic = "/bluerov2/odom";               /**< Vehicle odometry topic. */
    std::string thruster_prefix = "/bluerov2/cmd_thruster";  /**< Thruster command prefix ("<prefix>1..6"). */
    std::string tilt_topic = "/bluerov2/cmd_tilt";           /**< Camera tilt command topic (rad). */
    std::string sonar_topic = "/bluerov2/sonar";             /**< Ping360 sonar scan topic (empty disables). */
    std::string imu_topic = "/bluerov2/imu";                 /**< Onboard IMU topic (empty disables). */
    std::string image_topic = "/bluerov2/image";             /**< Front camera image topic (empty disables). */
    std::string joint_states_topic = "/bluerov2/joint_states"; /**< Thruster/camera joint states topic (empty disables). */
    double max_thrust_n = 20.0;                              /**< Per-thruster force clamp in Newtons. */
    double max_linear_speed = 1.0;                           /**< Safety linear velocity clamp (m/s). */
    double max_angular_speed = 1.0;                          /**< Safety angular velocity clamp (rad/s). */
    double surge_gain_n = 15.0;                              /**< Mixing gain from surge velocity (m/s) to thrust (N). */
    double sway_gain_n = 15.0;                               /**< Mixing gain from sway velocity (m/s) to thrust (N). */
    double heave_gain_n = 15.0;                              /**< Mixing gain from heave velocity (m/s) to thrust (N). */
    double yaw_gain_n = 10.0;                                /**< Mixing gain from yaw rate (rad/s) to torque thrust (N). */
    double tilt_min_rad = -1.0471975512;                     /**< Minimum camera tilt angle (-pi/3 rad). */
    double tilt_max_rad = 1.0471975512;                      /**< Maximum camera tilt angle (+pi/3 rad). */
};

/**
 * @brief Configuration for a generic Twist-controlled ROS 2 robot.
 */
struct GenericRobotConfig {
    std::string name = "generic_robot";                 /**< Logical robot identifier returned by name(). */
    std::string cmd_vel_topic = "/cmd_vel";             /**< Velocity command topic. */
    std::string odom_topic = "/odom";                   /**< Odometry topic. */
    std::string scan_topic = "";                        /**< Optional LiDAR scan topic. */
    std::string imu_topic = "";                         /**< Optional IMU topic. */
    std::string camera_topic = "";                      /**< Optional camera topic. */
    KinematicsType kinematics = KinematicsType::DiffDrive; /**< Robot kinematic model. */
    double max_linear_speed = 1.0;                      /**< Safety linear velocity clamp (m/s). */
    double max_angular_speed = 1.5;                     /**< Safety angular velocity clamp (rad/s). */
};

/**
 * @brief Abstract base class for all robots controlled through robot_sdk.
 *
 * Provides Mode A direct velocity control, thread-safe odometry tracking,
 * coordinated safe-stop registration with ITransport, and a type-safe
 * composable module container.
 *
 * @note Subclasses should invoke stop() in their own destructor before base
 *       teardown so virtual dispatch remains valid and zero commands are sent.
 */
class IRobot {
public:
    /**
     * @brief Construct a robot bound to a shared transport instance.
     * @param transport Non-null shared pointer to an ITransport adapter.
     */
    explicit IRobot(std::shared_ptr<ITransport> transport);

    /**
     * @brief Unregister safe-stop callbacks and detach all attached modules.
     */
    virtual ~IRobot();

    IRobot(const IRobot&) = delete;
    IRobot& operator=(const IRobot&) = delete;

    /**
     * @brief Return the logical name of this robot instance.
     * @return Robot name string (e.g., "limo", "bluerov2").
     */
    virtual std::string name() const = 0;

    /**
     * @brief Return the kinematic model used by MotionController strategy selection.
     * @return KinematicsType enum value.
     */
    virtual KinematicsType kinematics() const = 0;

    /**
     * @brief Send a Mode A direct body-frame velocity command (safety-clamped).
     * @param cmd Desired linear and angular velocity.
     */
    virtual void setVelocity(const Twist& cmd) = 0;

    /**
     * @brief Immediately command zero velocity / zero actuator effort to stop the robot.
     */
    virtual void stop() = 0;

    /**
     * @brief Return the latest received odometry snapshot in a thread-safe manner.
     * @return Latest Odometry if available, otherwise std::nullopt.
     */
    virtual std::optional<Odometry> getOdometry() const;

    /**
     * @brief Convenience accessor returning only the Pose3D from getOdometry().
     * @return Latest Pose3D if odometry has been received, otherwise std::nullopt.
     */
    std::optional<Pose3D> getPose() const;

    /**
     * @brief Dynamically construct, attach, and store a module of type T.
     *
     * If a module of exact type T was already attached, it is detached and
     * replaced. The module is owned by this IRobot until destruction.
     *
     * @tparam T Module class inheriting from IModule.
     * @tparam Args Constructor argument types forwarded to T.
     * @param args Constructor arguments forwarded to T.
     * @return Reference to the newly attached module.
     */
    template <typename T, typename... Args>
    T& addModule(Args&&... args) {
        static_assert(std::is_base_of_v<IModule, T>, "T must inherit from IModule");
        auto mod = std::make_unique<T>(std::forward<Args>(args)...);
        if (transport_) {
            mod->attach(*transport_);
        }
        T& ref = *mod;
        const std::type_index key(typeid(T));
        std::lock_guard<std::mutex> lock(modules_mutex_);
        auto it = modules_.find(key);
        if (it != modules_.end() && it->second) {
            it->second->detach();
        }
        modules_[key] = std::move(mod);
        return ref;
    }

    /**
     * @brief Retrieve a previously attached module of type T, or nullptr if absent.
     * @tparam T Module class inheriting from IModule.
     * @return Non-owning pointer to the module, or nullptr if not attached.
     */
    template <typename T>
    T* getModule() const {
        std::lock_guard<std::mutex> lock(modules_mutex_);
        const std::type_index key(typeid(T));
        auto it = modules_.find(key);
        if (it != modules_.end()) {
            return static_cast<T*>(it->second.get());
        }
        for (const auto& entry : modules_) {
            if (auto* ptr = dynamic_cast<T*>(entry.second.get())) {
                return ptr;
            }
        }
        return nullptr;
    }

    /**
     * @brief Convenience accessor for an attached LidarModule.
     * @return Pointer to LidarModule, or nullptr if not attached.
     */
    LidarModule* lidar() const { return getModule<LidarModule>(); }

    /**
     * @brief Convenience accessor for an attached ImuModule.
     * @return Pointer to ImuModule, or nullptr if not attached.
     */
    ImuModule* imu() const { return getModule<ImuModule>(); }

    /**
     * @brief Convenience accessor for an attached CameraModule.
     * @return Pointer to CameraModule, or nullptr if not attached.
     */
    CameraModule* camera() const { return getModule<CameraModule>(); }

    /**
     * @brief Convenience accessor for an attached ArmModule.
     * @return Pointer to ArmModule, or nullptr if not attached.
     */
    ArmModule* arm() const { return getModule<ArmModule>(); }

    /**
     * @brief Convenience accessor for an attached JointStateModule.
     * @return Pointer to JointStateModule, or nullptr if not attached.
     */
    JointStateModule* jointStates() const { return getModule<JointStateModule>(); }

    /**
     * @brief Return the underlying transport shared by this robot.
     * @return Reference to the ITransport adapter.
     */
    ITransport& transport() { return *transport_; }

    /**
     * @brief Return the underlying transport (const overload).
     * @return Const reference to the ITransport adapter.
     */
    const ITransport& transport() const { return *transport_; }

protected:
    /**
     * @brief Subscribe to an odometry topic and populate the internal odometry snapshot.
     * @param odom_topic Topic name (e.g., "/wheel/odom" or "/odom").
     */
    void subscribeOdometryTopic(const std::string& odom_topic);

    /**
     * @brief Register this robot's stop() method with ITransport for Ctrl+C safe stop.
     */
    void registerSafeStop();

    /**
     * @brief Update the internal odometry snapshot directly (for custom subclasses).
     * @param odom New odometry sample.
     */
    void updateOdometry(const Odometry& odom);

    std::shared_ptr<ITransport> transport_;  /**< Shared transport adapter. */
    SubscriptionHandle odom_sub_;            /**< Odometry subscription handle. */
    uint64_t stop_registration_id_ = 0;      /**< ID returned by ITransport::registerRobot(). */
    mutable std::mutex odom_mutex_;          /**< Guards latest_odom_. */
    std::optional<Odometry> latest_odom_;    /**< Most recent odometry sample. */
    mutable std::mutex modules_mutex_;       /**< Guards modules_ map. */
    std::unordered_map<std::type_index, std::unique_ptr<IModule>> modules_; /**< Attached modules by type. */
};

/**
 * @brief AgileX LIMO mobile robot implementation (supports DiffDrive and Ackermann).
 *
 * Automatically subscribes to `config.odom_topic` (default `"/wheel/odom"`) and
 * attaches configured sensor/arm modules (`LidarModule`, `ImuModule`,
 * `CameraModule`, `ArmModule`) when their topic names or enable flags are set.
 */
class LimoRobot : public IRobot {
public:
    /**
     * @brief Construct a LimoRobot and bind its topics and optional modules.
     * @param transport Shared transport adapter.
     * @param config Topic, kinematics, safety clamp, and module configuration.
     */
    LimoRobot(std::shared_ptr<ITransport> transport, LimoConfig config = {});

    /**
     * @brief Stop the robot before destroying the LimoRobot instance.
     */
    ~LimoRobot() override;

    /** @copydoc IRobot::name */
    std::string name() const override { return "limo"; }

    /** @copydoc IRobot::kinematics */
    KinematicsType kinematics() const override {
        return active_kinematics_.load(std::memory_order_acquire);
    }

    /**
     * @brief Publish a clamped Twist command on `config.cmd_vel_topic`.
     * @param cmd Desired linear and angular velocity.
     */
    void setVelocity(const Twist& cmd) override;

    /** @copydoc IRobot::stop */
    void stop() override;

    /**
     * @brief Return the active configuration for this LIMO instance.
     * @return Const reference to LimoConfig.
     */
    const LimoConfig& config() const { return config_; }

    /**
     * @brief Switch the LIMO kinematic mode at runtime (e.g., DiffDrive <-> Ackermann).
     * @param mode New KinematicsType value.
     */
    void setKinematics(KinematicsType mode) {
        active_kinematics_.store(mode, std::memory_order_release);
    }

    /**
     * @brief Check whether a chassis motion mode has been detected via `config.status_topic`.
     * @return True if at least one status message updated kinematics, false otherwise.
     */
    bool hasDetectedKinematics() const {
        return kinematics_detected_.load(std::memory_order_acquire);
    }

private:
    LimoConfig config_;
    std::atomic<KinematicsType> active_kinematics_{KinematicsType::DiffDrive};
    std::atomic<bool> kinematics_detected_{false};
    SubscriptionHandle status_sub_;
};

/**
 * @brief BlueROV2 6-DOF underwater vehicle implementation (`bluerov2_ppe`).
 *
 * Converts body-frame Twist commands into 6 individual thruster forces (in Newtons)
 * using the verified thruster mixing matrix and clamps each thruster to
 * `[-max_thrust_n, +max_thrust_n]`.
 */
class BlueRov2Robot : public IRobot {
public:
    /**
     * @brief Construct a BlueRov2Robot and bind its thrusters, tilt, and sensors.
     * @param transport Shared transport adapter.
     * @param config Topic prefixes, thrust/velocity limits, and mixing gains.
     */
    BlueRov2Robot(std::shared_ptr<ITransport> transport, BlueRov2Config config = {});

    /**
     * @brief Zero all 6 thrusters before destroying the BlueRov2Robot instance.
     */
    ~BlueRov2Robot() override;

    /** @copydoc IRobot::name */
    std::string name() const override { return "bluerov2"; }

    /** @copydoc IRobot::kinematics */
    KinematicsType kinematics() const override { return KinematicsType::Holonomic3D; }

    /**
     * @brief Mix a clamped 6-DOF Twist command into 6 thruster forces and publish them.
     * @param cmd Desired body-frame velocity (surge vx, sway vy, heave vz, yaw wz).
     */
    void setVelocity(const Twist& cmd) override;

    /** @copydoc IRobot::stop */
    void stop() override;

    /**
     * @brief Directly command all 6 thrusters in Newtons (each clamped to +/- max_thrust_n).
     * @param thrusts_n Force array for thrusters 1 through 6 in Newtons.
     */
    void setThrusters(const std::array<double, 6>& thrusts_n);

    /**
     * @brief Command the front camera tilt angle (clamped to [tilt_min_rad, tilt_max_rad]).
     * @param radians Desired camera tilt angle in radians.
     */
    void setCameraTilt(double radians);

    /**
     * @brief Return the active BlueROV2 configuration.
     * @return Const reference to BlueRov2Config.
     */
    const BlueRov2Config& config() const { return config_; }

private:
    BlueRov2Config config_;
    std::array<std::string, 6> thruster_topics_;
};

/**
 * @brief Zero-boilerplate generic robot controlled via standard Twist + Odometry topics.
 */
class GenericRobot : public IRobot {
public:
    /**
     * @brief Construct a GenericRobot from a GenericRobotConfig.
     * @param transport Shared transport adapter.
     * @param config Name, topics, kinematics, and velocity clamp configuration.
     */
    GenericRobot(std::shared_ptr<ITransport> transport, GenericRobotConfig config = {});

    /**
     * @brief Stop the robot before destroying the GenericRobot instance.
     */
    ~GenericRobot() override;

    /** @copydoc IRobot::name */
    std::string name() const override { return config_.name; }

    /** @copydoc IRobot::kinematics */
    KinematicsType kinematics() const override { return config_.kinematics; }

    /**
     * @brief Publish a clamped Twist command on `config.cmd_vel_topic`.
     * @param cmd Desired body-frame velocity.
     */
    void setVelocity(const Twist& cmd) override;

    /** @copydoc IRobot::stop */
    void stop() override;

    /**
     * @brief Return the active configuration of this generic robot.
     * @return Const reference to GenericRobotConfig.
     */
    const GenericRobotConfig& config() const { return config_; }

private:
    GenericRobotConfig config_;
};

} // namespace robot_sdk
