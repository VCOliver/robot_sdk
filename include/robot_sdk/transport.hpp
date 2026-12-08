/**
 * @file transport.hpp
 * @brief Transport abstraction port (ITransport) and adapters (Ros2Transport, MockTransport).
 *
 * This header defines the Hexagonal Architecture boundary between robot_sdk
 * domain logic and the underlying middleware. Zero ROS 2 headers are included here;
 * Ros2Transport hides all rclcpp details behind a PIMPL pointer.
 */

#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <robot_sdk/types.hpp>

namespace robot_sdk {

class Ros2Transport;

namespace detail {
/**
 * @brief Internal friend bridge used solely by ros2_native.hpp to access the ROS 2 node.
 */
struct Ros2NativeAccessor;
} // namespace detail

/**
 * @brief Numeric identifier assigned to an active topic subscription.
 */
using SubscriptionId = uint64_t;

/**
 * @brief RAII handle representing an active subscription on an ITransport.
 *
 * Automatically unsubscribes when destroyed or reassigned. Move-only.
 */
class SubscriptionHandle {
public:
    /**
     * @brief Construct an empty (inactive) subscription handle.
     */
    SubscriptionHandle() = default;

    /**
     * @brief Construct an active handle bound to a subscription ID and cleanup callback.
     * @param id Unique subscription identifier.
     * @param unsubscribe Callback invoked once when the handle is reset or destroyed.
     */
    SubscriptionHandle(SubscriptionId id, std::function<void()> unsubscribe)
        : id_(id), unsubscribe_(std::move(unsubscribe)) {}

    /**
     * @brief Destroy the handle and unsubscribe automatically if still active.
     */
    ~SubscriptionHandle() {
        reset();
    }

    /**
     * @brief Move-construct a subscription handle, transferring ownership.
     * @param other Source handle (left empty after move).
     */
    SubscriptionHandle(SubscriptionHandle&& other) noexcept
        : id_(other.id_), unsubscribe_(std::move(other.unsubscribe_)) {
        other.id_ = 0;
        other.unsubscribe_ = nullptr;
    }

    /**
     * @brief Move-assign a subscription handle, releasing any existing subscription first.
     * @param other Source handle (left empty after move).
     * @return Reference to this handle.
     */
    SubscriptionHandle& operator=(SubscriptionHandle&& other) noexcept {
        if (this != &other) {
            reset();
            id_ = other.id_;
            unsubscribe_ = std::move(other.unsubscribe_);
            other.id_ = 0;
            other.unsubscribe_ = nullptr;
        }
        return *this;
    }

    SubscriptionHandle(const SubscriptionHandle&) = delete;
    SubscriptionHandle& operator=(const SubscriptionHandle&) = delete;

    /**
     * @brief Return the numeric subscription identifier (0 if inactive).
     * @return SubscriptionId assigned by the transport.
     */
    SubscriptionId id() const noexcept {
        return id_;
    }

    /**
     * @brief Check whether this handle currently owns an active subscription.
     * @return True if active, false if empty or already reset.
     */
    explicit operator bool() const noexcept {
        return static_cast<bool>(unsubscribe_);
    }

    /**
     * @brief Unsubscribe immediately and reset this handle to empty.
     */
    void reset() {
        if (unsubscribe_) {
            auto cb = std::move(unsubscribe_);
            unsubscribe_ = nullptr;
            id_ = 0;
            cb();
        }
    }

private:
    SubscriptionId id_ = 0;
    std::function<void()> unsubscribe_;
};

/**
 * @brief Abstract transport port decoupling robots, modules, and controllers from middleware.
 *
 * Implementations must be thread-safe for concurrent publishing, subscription
 * management, and shutdown/stop coordination.
 */
class ITransport {
public:
    /**
     * @brief Virtual destructor for polymorphic transport adapters.
     */
    virtual ~ITransport() = default;

    /**
     * @brief Publish a velocity command (Twist) to the specified topic.
     * @param topic Destination topic name (e.g., "/cmd_vel").
     * @param cmd Velocity command in body frame.
     */
    virtual void publishTwist(const std::string& topic, const Twist& cmd) = 0;

    /**
     * @brief Publish a 64-bit floating-point scalar value to the specified topic.
     * @param topic Destination topic name (e.g., "/bluerov2/cmd_thruster1").
     * @param value Scalar floating-point value.
     */
    virtual void publishScalar(const std::string& topic, double value) = 0;

    /**
     * @brief Publish a boolean flag to the specified topic.
     * @param topic Destination topic name.
     * @param value Boolean value to publish.
     */
    virtual void publishBool(const std::string& topic, bool value) = 0;

    /**
     * @brief Publish a UTF-8 string message to the specified topic.
     * @param topic Destination topic name.
     * @param value String payload to publish.
     */
    virtual void publishString(const std::string& topic, const std::string& value) = 0;

    /**
     * @brief Publish a 3D vector to the specified topic.
     * @param topic Destination topic name.
     * @param value 3D vector payload to publish.
     */
    virtual void publishVector3(const std::string& topic, const Vec3& value) = 0;

    /**
     * @brief Publish an articulated joint state command or snapshot to the specified topic.
     *
     * Default implementation is a no-op so external custom ITransport subclasses
     * do not need to override it.
     *
     * @param topic Destination topic name (e.g., "/joint_states").
     * @param msg JointState payload (names, positions, optional velocities/efforts).
     */
    virtual void publishJointState(const std::string& topic, const JointState& msg) {
        (void)topic;
        (void)msg;
    }

    /**
     * @brief Call a myCobot-style SetCoords service to move the end-effector to Cartesian coordinates.
     *
     * Default implementation is a safe no-op returning false so external custom
     * ITransport subclasses do not need to override it.
     *
     * @param service Service name (e.g., "/set_coords").
     * @param coords Target end-effector pose (mm and degrees).
     * @param speed Joint/Cartesian motion speed in [1, 100].
     * @param mode Trajectory interpolation mode (Angular or Linear).
     * @param timeout_sec Maximum wait duration in seconds for service discovery and reply.
     * @return True if the service accepted and executed the command, false otherwise.
     */
    virtual bool callArmSetCoords(
        const std::string& service,
        const ArmCoords& coords,
        int speed,
        ArmMoveMode mode,
        double timeout_sec = 2.0) {
        (void)service;
        (void)coords;
        (void)speed;
        (void)mode;
        (void)timeout_sec;
        return false;
    }

    /**
     * @brief Call a myCobot-style GetCoords service to read the current end-effector pose.
     *
     * Default implementation is a safe no-op returning std::nullopt.
     *
     * @param service Service name (e.g., "/get_coords").
     * @param timeout_sec Maximum wait duration in seconds for service discovery and reply.
     * @return Current ArmCoords if the call succeeded with finite values, otherwise std::nullopt.
     */
    virtual std::optional<ArmCoords> callArmGetCoords(
        const std::string& service,
        double timeout_sec = 2.0) {
        (void)service;
        (void)timeout_sec;
        return std::nullopt;
    }

    /**
     * @brief Call a myCobot-style SetAngles service to command all 6 joint angles in degrees.
     *
     * Default implementation is a safe no-op returning false.
     *
     * @param service Service name (e.g., "/set_angles").
     * @param angles_deg Target joint angles [J1..J6] in degrees.
     * @param speed Motion speed in [1, 100].
     * @param timeout_sec Maximum wait duration in seconds for service discovery and reply.
     * @return True if the service accepted the command, false otherwise.
     */
    virtual bool callArmSetAngles(
        const std::string& service,
        const std::array<double, 6>& angles_deg,
        int speed,
        double timeout_sec = 2.0) {
        (void)service;
        (void)angles_deg;
        (void)speed;
        (void)timeout_sec;
        return false;
    }

    /**
     * @brief Call a myCobot-style GetAngles service to read the current 6 joint angles in degrees.
     *
     * Default implementation is a safe no-op returning std::nullopt.
     *
     * @param service Service name (e.g., "/get_angles").
     * @param timeout_sec Maximum wait duration in seconds for service discovery and reply.
     * @return Array of 6 finite joint angles in degrees on success, otherwise std::nullopt.
     */
    virtual std::optional<std::array<double, 6>> callArmGetAngles(
        const std::string& service,
        double timeout_sec = 2.0) {
        (void)service;
        (void)timeout_sec;
        return std::nullopt;
    }

    /**
     * @brief Call a myCobot-style GripperStatus service to open or close the adaptive gripper.
     *
     * Default implementation is a safe no-op returning false.
     *
     * @param service Service name (e.g., "/set_gripper").
     * @param open True to open the gripper, false to close it.
     * @param timeout_sec Maximum wait duration in seconds for service discovery and reply.
     * @return True if the service accepted the command, false otherwise.
     */
    virtual bool callArmSetGripper(
        const std::string& service,
        bool open,
        double timeout_sec = 2.0) {
        (void)service;
        (void)open;
        (void)timeout_sec;
        return false;
    }

    /**
     * @brief Subscribe to odometry messages on the given topic.
     * @param topic Source topic name (e.g., "/wheel/odom" or "/odom").
     * @param callback Invoked whenever a new Odometry sample arrives.
     * @return RAII SubscriptionHandle that unsubscribes on destruction.
     */
    virtual SubscriptionHandle subscribeOdometry(
        const std::string& topic,
        std::function<void(const Odometry&)> callback) = 0;

    /**
     * @brief Subscribe to 2D laser scan or sonar scan messages.
     * @param topic Source topic name (e.g., "/scan" or "/bluerov2/sonar").
     * @param callback Invoked whenever a new LaserScan arrives.
     * @return RAII SubscriptionHandle that unsubscribes on destruction.
     */
    virtual SubscriptionHandle subscribeLaserScan(
        const std::string& topic,
        std::function<void(const LaserScan&)> callback) = 0;

    /**
     * @brief Subscribe to IMU orientation and inertial measurements.
     * @param topic Source topic name (e.g., "/imu").
     * @param callback Invoked whenever a new ImuData sample arrives.
     * @return RAII SubscriptionHandle that unsubscribes on destruction.
     */
    virtual SubscriptionHandle subscribeImu(
        const std::string& topic,
        std::function<void(const ImuData&)> callback) = 0;

    /**
     * @brief Subscribe to raw camera image frames.
     * @param topic Source topic name (e.g., "/camera/color/image_raw").
     * @param callback Invoked whenever a new ImageData frame arrives.
     * @return RAII SubscriptionHandle that unsubscribes on destruction.
     */
    virtual SubscriptionHandle subscribeImage(
        const std::string& topic,
        std::function<void(const ImageData&)> callback) = 0;

    /**
     * @brief Subscribe to articulated joint state messages.
     * @param topic Source topic name (e.g., "/joint_states").
     * @param callback Invoked whenever a new JointState sample arrives.
     * @return RAII SubscriptionHandle that unsubscribes on destruction.
     */
    virtual SubscriptionHandle subscribeJointState(
        const std::string& topic,
        std::function<void(const JointState&)> callback) = 0;

    /**
     * @brief Subscribe to 64-bit floating-point scalar messages.
     * @param topic Source topic name.
     * @param callback Invoked whenever a new scalar value arrives.
     * @return RAII SubscriptionHandle that unsubscribes on destruction.
     */
    virtual SubscriptionHandle subscribeScalar(
        const std::string& topic,
        std::function<void(double)> callback) = 0;

    /**
     * @brief Subscribe to AgileX LIMO chassis status to detect kinematic motion mode.
     *
     * Default implementation is a no-op returning an empty handle so external
     * custom ITransport subclasses do not need to override it.
     *
     * @param topic Status topic name (e.g., "/limo_status").
     * @param callback Invoked whenever a status message reports a KinematicsType.
     * @return RAII SubscriptionHandle (empty if unsupported by the transport/build).
     */
    virtual SubscriptionHandle subscribeLimoMotionMode(
        const std::string& topic,
        std::function<void(KinematicsType)> callback) {
        (void)topic;
        (void)callback;
        return {};
    }

    /**
     * @brief Register a safe-stop callback for a robot or motion controller.
     *
     * Registered callbacks are invoked in order when requestStopAll() runs
     * (including on SIGINT/SIGTERM before ROS 2 DDS teardown).
     *
     * @param stop_callback Callable that cancels motion or publishes zero commands.
     * @return Unique registration ID used with unregisterRobot().
     */
    virtual uint64_t registerRobot(std::function<void()> stop_callback) = 0;

    /**
     * @brief Unregister a previously registered safe-stop callback.
     * @param registration_id Identifier returned by registerRobot().
     */
    virtual void unregisterRobot(uint64_t registration_id) = 0;

    /**
     * @brief Check whether shutdown / emergency stop has been requested.
     * @return True if shutdown or requestStopAll() has been triggered.
     */
    virtual bool isShutdownRequested() const = 0;

    /**
     * @brief Trigger safe stop across all registered robots and controllers.
     */
    virtual void requestStopAll() = 0;
};

/**
 * @brief Configuration options for initializing Ros2Transport.
 */
struct Ros2TransportOptions {
    std::string node_name = "robot_sdk_node"; /**< ROS 2 node name. */
    std::string node_namespace = "";          /**< Optional ROS 2 namespace. */
    bool install_signal_handlers = true;      /**< Intercept SIGINT/SIGTERM for safe stop before DDS teardown. */
    int stop_flush_ms = 50;                   /**< Flush delay in milliseconds after sending stop commands. */
};

/**
 * @brief Production ROS 2 transport adapter hidden behind a PIMPL boundary.
 *
 * Manages rclcpp initialization, an internal rclcpp::Node, a background
 * SingleThreadedExecutor spin thread, lazy publisher caching, and safe SIGINT
 * interception that stops registered robots while DDS is still live.
 */
class Ros2Transport : public ITransport {
public:
    /**
     * @brief Construct and start the ROS 2 transport with the given options.
     * @param options Node name, namespace, signal-handler, and flush configuration.
     */
    explicit Ros2Transport(const Ros2TransportOptions& options = {});

    /**
     * @brief Construct and start the ROS 2 transport with a custom node name.
     * @param node_name Name assigned to the internal rclcpp::Node.
     */
    explicit Ros2Transport(const std::string& node_name);

    /**
     * @brief Stop all registered robots, flush commands, join spin thread, and shut down ROS 2.
     */
    ~Ros2Transport() override;

    Ros2Transport(const Ros2Transport&) = delete;
    Ros2Transport& operator=(const Ros2Transport&) = delete;

    /** @copydoc ITransport::publishTwist */
    void publishTwist(const std::string& topic, const Twist& cmd) override;

    /** @copydoc ITransport::publishScalar */
    void publishScalar(const std::string& topic, double value) override;

    /** @copydoc ITransport::publishBool */
    void publishBool(const std::string& topic, bool value) override;

    /** @copydoc ITransport::publishString */
    void publishString(const std::string& topic, const std::string& value) override;

    /** @copydoc ITransport::publishVector3 */
    void publishVector3(const std::string& topic, const Vec3& value) override;

    /** @copydoc ITransport::publishJointState */
    void publishJointState(const std::string& topic, const JointState& msg) override;

    /** @copydoc ITransport::callArmSetCoords */
    bool callArmSetCoords(
        const std::string& service,
        const ArmCoords& coords,
        int speed,
        ArmMoveMode mode,
        double timeout_sec = 2.0) override;

    /** @copydoc ITransport::callArmGetCoords */
    std::optional<ArmCoords> callArmGetCoords(
        const std::string& service,
        double timeout_sec = 2.0) override;

    /** @copydoc ITransport::callArmSetAngles */
    bool callArmSetAngles(
        const std::string& service,
        const std::array<double, 6>& angles_deg,
        int speed,
        double timeout_sec = 2.0) override;

    /** @copydoc ITransport::callArmGetAngles */
    std::optional<std::array<double, 6>> callArmGetAngles(
        const std::string& service,
        double timeout_sec = 2.0) override;

    /** @copydoc ITransport::callArmSetGripper */
    bool callArmSetGripper(
        const std::string& service,
        bool open,
        double timeout_sec = 2.0) override;

    /** @copydoc ITransport::subscribeOdometry */
    SubscriptionHandle subscribeOdometry(
        const std::string& topic,
        std::function<void(const Odometry&)> callback) override;

    /** @copydoc ITransport::subscribeLaserScan */
    SubscriptionHandle subscribeLaserScan(
        const std::string& topic,
        std::function<void(const LaserScan&)> callback) override;

    /** @copydoc ITransport::subscribeImu */
    SubscriptionHandle subscribeImu(
        const std::string& topic,
        std::function<void(const ImuData&)> callback) override;

    /** @copydoc ITransport::subscribeImage */
    SubscriptionHandle subscribeImage(
        const std::string& topic,
        std::function<void(const ImageData&)> callback) override;

    /** @copydoc ITransport::subscribeJointState */
    SubscriptionHandle subscribeJointState(
        const std::string& topic,
        std::function<void(const JointState&)> callback) override;

    /** @copydoc ITransport::subscribeScalar */
    SubscriptionHandle subscribeScalar(
        const std::string& topic,
        std::function<void(double)> callback) override;

    /** @copydoc ITransport::subscribeLimoMotionMode */
    SubscriptionHandle subscribeLimoMotionMode(
        const std::string& topic,
        std::function<void(KinematicsType)> callback) override;

    /** @copydoc ITransport::registerRobot */
    uint64_t registerRobot(std::function<void()> stop_callback) override;

    /** @copydoc ITransport::unregisterRobot */
    void unregisterRobot(uint64_t registration_id) override;

    /** @copydoc ITransport::isShutdownRequested */
    bool isShutdownRequested() const override;

    /** @copydoc ITransport::requestStopAll */
    void requestStopAll() override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    friend struct detail::Ros2NativeAccessor;
};

/**
 * @brief Thread-safe in-memory ITransport test double for unit testing without ROS 2.
 *
 * Records all published commands per topic and lets tests synchronously inject
 * simulated sensor messages or shutdown events.
 */
class MockTransport : public ITransport {
public:
    /**
     * @brief Construct an empty MockTransport ready for recording and injection.
     */
    MockTransport() = default;

    /**
     * @brief Destroy the MockTransport.
     */
    ~MockTransport() override = default;

    /** @copydoc ITransport::publishTwist */
    void publishTwist(const std::string& topic, const Twist& cmd) override;

    /** @copydoc ITransport::publishScalar */
    void publishScalar(const std::string& topic, double value) override;

    /** @copydoc ITransport::publishBool */
    void publishBool(const std::string& topic, bool value) override;

    /** @copydoc ITransport::publishString */
    void publishString(const std::string& topic, const std::string& value) override;

    /** @copydoc ITransport::publishVector3 */
    void publishVector3(const std::string& topic, const Vec3& value) override;

    /** @copydoc ITransport::publishJointState */
    void publishJointState(const std::string& topic, const JointState& msg) override;

    /** @copydoc ITransport::callArmSetCoords */
    bool callArmSetCoords(
        const std::string& service,
        const ArmCoords& coords,
        int speed,
        ArmMoveMode mode,
        double timeout_sec = 2.0) override;

    /** @copydoc ITransport::callArmGetCoords */
    std::optional<ArmCoords> callArmGetCoords(
        const std::string& service,
        double timeout_sec = 2.0) override;

    /** @copydoc ITransport::callArmSetAngles */
    bool callArmSetAngles(
        const std::string& service,
        const std::array<double, 6>& angles_deg,
        int speed,
        double timeout_sec = 2.0) override;

    /** @copydoc ITransport::callArmGetAngles */
    std::optional<std::array<double, 6>> callArmGetAngles(
        const std::string& service,
        double timeout_sec = 2.0) override;

    /** @copydoc ITransport::callArmSetGripper */
    bool callArmSetGripper(
        const std::string& service,
        bool open,
        double timeout_sec = 2.0) override;

    /** @copydoc ITransport::subscribeOdometry */
    SubscriptionHandle subscribeOdometry(
        const std::string& topic,
        std::function<void(const Odometry&)> callback) override;

    /** @copydoc ITransport::subscribeLaserScan */
    SubscriptionHandle subscribeLaserScan(
        const std::string& topic,
        std::function<void(const LaserScan&)> callback) override;

    /** @copydoc ITransport::subscribeImu */
    SubscriptionHandle subscribeImu(
        const std::string& topic,
        std::function<void(const ImuData&)> callback) override;

    /** @copydoc ITransport::subscribeImage */
    SubscriptionHandle subscribeImage(
        const std::string& topic,
        std::function<void(const ImageData&)> callback) override;

    /** @copydoc ITransport::subscribeJointState */
    SubscriptionHandle subscribeJointState(
        const std::string& topic,
        std::function<void(const JointState&)> callback) override;

    /** @copydoc ITransport::subscribeScalar */
    SubscriptionHandle subscribeScalar(
        const std::string& topic,
        std::function<void(double)> callback) override;

    /** @copydoc ITransport::subscribeLimoMotionMode */
    SubscriptionHandle subscribeLimoMotionMode(
        const std::string& topic,
        std::function<void(KinematicsType)> callback) override;

    /** @copydoc ITransport::registerRobot */
    uint64_t registerRobot(std::function<void()> stop_callback) override;

    /** @copydoc ITransport::unregisterRobot */
    void unregisterRobot(uint64_t registration_id) override;

    /** @copydoc ITransport::isShutdownRequested */
    bool isShutdownRequested() const override;

    /** @copydoc ITransport::requestStopAll */
    void requestStopAll() override;

    // -------------------------------------------------------------------------
    // Test Injection & Inspection API
    // -------------------------------------------------------------------------

    /**
     * @brief Inject a simulated Odometry message to all subscribers on a topic.
     * @param topic Topic name matching subscriber registration.
     * @param msg Odometry payload to deliver.
     */
    void injectOdometry(const std::string& topic, const Odometry& msg);

    /**
     * @brief Inject a simulated LaserScan message to all subscribers on a topic.
     * @param topic Topic name matching subscriber registration.
     * @param msg LaserScan payload to deliver.
     */
    void injectLaserScan(const std::string& topic, const LaserScan& msg);

    /**
     * @brief Inject a simulated ImuData message to all subscribers on a topic.
     * @param topic Topic name matching subscriber registration.
     * @param msg ImuData payload to deliver.
     */
    void injectImu(const std::string& topic, const ImuData& msg);

    /**
     * @brief Inject a simulated ImageData frame to all subscribers on a topic.
     * @param topic Topic name matching subscriber registration.
     * @param msg ImageData payload to deliver.
     */
    void injectImage(const std::string& topic, const ImageData& msg);

    /**
     * @brief Inject a simulated JointState message to all subscribers on a topic.
     * @param topic Topic name matching subscriber registration.
     * @param msg JointState payload to deliver.
     */
    void injectJointState(const std::string& topic, const JointState& msg);

    /**
     * @brief Inject a simulated scalar value to all subscribers on a topic.
     * @param topic Topic name matching subscriber registration.
     * @param value Scalar payload to deliver.
     */
    void injectScalar(const std::string& topic, double value);

    /**
     * @brief Inject a simulated AgileX LIMO chassis motion mode to subscribers on a topic.
     * @param topic Status topic name (e.g., "/limo_status").
     * @param mode KinematicsType reported by the chassis status.
     */
    void injectLimoMotionMode(const std::string& topic, KinematicsType mode);

    /**
     * @brief Return the most recently published Twist command on a topic.
     * @param topic Topic name to inspect.
     * @return Latest Twist if any was published, otherwise std::nullopt.
     */
    std::optional<Twist> lastTwist(const std::string& topic) const;

    /**
     * @brief Return the full chronological history of Twist commands on a topic.
     * @param topic Topic name to inspect.
     * @return Vector of published Twist messages (empty if none).
     */
    std::vector<Twist> twistHistory(const std::string& topic) const;

    /**
     * @brief Return the most recently published scalar value on a topic.
     * @param topic Topic name to inspect.
     * @return Latest scalar value if any was published, otherwise std::nullopt.
     */
    std::optional<double> lastScalar(const std::string& topic) const;

    /**
     * @brief Return the full chronological history of scalar values on a topic.
     * @param topic Topic name to inspect.
     * @return Vector of published scalar values (empty if none).
     */
    std::vector<double> scalarHistory(const std::string& topic) const;

    /**
     * @brief Return the most recently published boolean value on a topic.
     * @param topic Topic name to inspect.
     * @return Latest boolean if any was published, otherwise std::nullopt.
     */
    std::optional<bool> lastBool(const std::string& topic) const;

    /**
     * @brief Return the most recently published string value on a topic.
     * @param topic Topic name to inspect.
     * @return Latest string if any was published, otherwise std::nullopt.
     */
    std::optional<std::string> lastString(const std::string& topic) const;

    /**
     * @brief Return the most recently published Vec3 value on a topic.
     * @param topic Topic name to inspect.
     * @return Latest Vec3 if any was published, otherwise std::nullopt.
     */
    std::optional<Vec3> lastVector3(const std::string& topic) const;

    /**
     * @brief Return the most recently published JointState message on a topic.
     * @param topic Topic name to inspect.
     * @return Latest JointState if any was published, otherwise std::nullopt.
     */
    std::optional<JointState> lastJointState(const std::string& topic) const;

    /**
     * @brief Return the full chronological history of JointState messages on a topic.
     * @param topic Topic name to inspect.
     * @return Vector of published JointState messages (empty if none).
     */
    std::vector<JointState> jointStateHistory(const std::string& topic) const;

    /**
     * @brief Configure the simulated response returned by callArmGetCoords().
     * @param coords Simulated current Cartesian pose.
     */
    void setMockArmCoords(const ArmCoords& coords);

    /**
     * @brief Configure the simulated response returned by callArmGetAngles().
     * @param angles_deg Simulated current joint angles [J1..J6] in degrees.
     */
    void setMockArmAnglesDeg(const std::array<double, 6>& angles_deg);

    /**
     * @brief Configure whether simulated arm services succeed or act unavailable.
     * @param available True to simulate available arm services, false to fail/timeout.
     */
    void setArmServiceAvailable(bool available);

    /**
     * @brief Return the most recently sent ArmCoords on a SetCoords service.
     * @param service Service name to inspect (e.g., "/set_coords").
     * @return Latest ArmCoords if any call succeeded, otherwise std::nullopt.
     */
    std::optional<ArmCoords> lastArmCoords(const std::string& service) const;

    /**
     * @brief Return the full chronological history of ArmCoords sent to a service.
     * @param service Service name to inspect.
     * @return Vector of recorded ArmCoords (empty if none).
     */
    std::vector<ArmCoords> armCoordsHistory(const std::string& service) const;

    /**
     * @brief Return the most recently sent joint angles (deg) on a SetAngles service.
     * @param service Service name to inspect (e.g., "/set_angles").
     * @return Latest 6-element joint angle array in degrees, otherwise std::nullopt.
     */
    std::optional<std::array<double, 6>> lastArmAnglesDeg(const std::string& service) const;

    /**
     * @brief Return the most recently sent gripper open/close flag on a GripperStatus service.
     * @param service Service name to inspect (e.g., "/set_gripper").
     * @return Latest boolean open flag (true=open, false=close), otherwise std::nullopt.
     */
    std::optional<bool> lastArmGripperOpen(const std::string& service) const;

    /**
     * @brief Simulate a process shutdown (Ctrl+C) by triggering requestStopAll().
     */
    void simulateShutdown();

    /**
     * @brief Clear all recorded message histories, subscriptions, stop callbacks, and flags.
     */
    void reset();

private:
    mutable std::mutex mutex_;
    std::atomic<bool> shutdown_requested_{false};
    SubscriptionId next_sub_id_ = 1;
    uint64_t next_robot_id_ = 1;

    std::unordered_map<std::string, std::vector<Twist>> twist_history_;
    std::unordered_map<std::string, std::vector<double>> scalar_history_;
    std::unordered_map<std::string, std::vector<bool>> bool_history_;
    std::unordered_map<std::string, std::vector<std::string>> string_history_;
    std::unordered_map<std::string, std::vector<Vec3>> vector3_history_;
    std::unordered_map<std::string, std::vector<JointState>> joint_state_history_;

    bool arm_service_available_ = true;
    std::optional<ArmCoords> mock_arm_coords_;
    std::optional<std::array<double, 6>> mock_arm_angles_deg_;
    std::unordered_map<std::string, std::vector<ArmCoords>> arm_coords_history_;
    std::unordered_map<std::string, std::vector<std::array<double, 6>>> arm_angles_deg_history_;
    std::unordered_map<std::string, std::vector<bool>> arm_gripper_history_;

    template <typename T>
    struct SubEntry {
        SubscriptionId id = 0;
        std::string topic;
        std::function<void(const T&)> callback;
    };

    std::vector<SubEntry<Odometry>> odom_subs_;
    std::vector<SubEntry<LaserScan>> scan_subs_;
    std::vector<SubEntry<ImuData>> imu_subs_;
    std::vector<SubEntry<ImageData>> image_subs_;
    std::vector<SubEntry<JointState>> joint_subs_;
    std::vector<SubEntry<double>> scalar_subs_;
    std::vector<SubEntry<KinematicsType>> limo_mode_subs_;

    std::unordered_map<uint64_t, std::function<void()>> stop_callbacks_;
};

} // namespace robot_sdk
