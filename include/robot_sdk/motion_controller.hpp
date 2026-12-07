/**
 * @file motion_controller.hpp
 * @brief Mode B closed-loop motion controller and kinematic strategies.
 *
 * Separates closed-loop goal/waypoint execution (MotionController) from
 * robot-specific velocity computation (IMotionStrategy: DiffDriveStrategy,
 * AckermannStrategy, Holonomic3DStrategy).
 */

#pragma once

#include <atomic>
#include <cstdint>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <robot_sdk/robot.hpp>
#include <robot_sdk/types.hpp>

namespace robot_sdk {

/**
 * @brief Strategy interface computing body-frame velocities toward a target Pose3D.
 */
class IMotionStrategy {
public:
    /**
     * @brief Virtual destructor for polymorphic motion strategies.
     */
    virtual ~IMotionStrategy() = default;

    /**
     * @brief Return the human-readable name of this strategy.
     * @return Strategy name string (e.g., "DiffDrive", "Ackermann", "Holonomic3D").
     */
    virtual std::string name() const = 0;

    /**
     * @brief Compute the next body-frame velocity command to move from current toward goal.
     * @param current Current robot pose in odometry frame.
     * @param goal Target pose in odometry frame.
     * @param params Tuning gains, speed limits, and tolerances.
     * @return Body-frame Twist command to send to IRobot::setVelocity().
     */
    virtual Twist computeVelocity(
        const Pose3D& current,
        const Pose3D& goal,
        const MotionParams& params) = 0;

    /**
     * @brief Check whether the current pose satisfies the goal tolerance.
     * @param current Current robot pose in odometry frame.
     * @param goal Target pose in odometry frame.
     * @param params Position and yaw tolerance thresholds.
     * @return True if the goal is considered reached, false otherwise.
     */
    virtual bool isGoalReached(
        const Pose3D& current,
        const Pose3D& goal,
        const MotionParams& params) const = 0;

    /**
     * @brief Reset any internal strategy state between sequential goals.
     */
    virtual void reset() {}
};

/**
 * @brief Closed-loop strategy for differential-drive / skid-steer robots.
 *
 * Rotates in place when heading error is large, drives smoothly toward the
 * target using proportional linear + angular control, and optionally aligns
 * with the final goal yaw once within position_tolerance.
 */
class DiffDriveStrategy : public IMotionStrategy {
public:
    /**
     * @brief Construct a DiffDriveStrategy.
     */
    DiffDriveStrategy() = default;

    /** @copydoc IMotionStrategy::name */
    std::string name() const override { return "DiffDrive"; }

    /** @copydoc IMotionStrategy::computeVelocity */
    Twist computeVelocity(
        const Pose3D& current,
        const Pose3D& goal,
        const MotionParams& params) override;

    /** @copydoc IMotionStrategy::isGoalReached */
    bool isGoalReached(
        const Pose3D& current,
        const Pose3D& goal,
        const MotionParams& params) const override;
};

/**
 * @brief Closed-loop strategy for Ackermann (car-like) steering vehicles.
 *
 * Enforces the non-holonomic constraint that angular steering commands are
 * always paired with a non-zero linear velocity of at least
 * `params.min_ackermann_linear_speed` (supports reversing arcs when the target
 * lies behind the vehicle).
 */
class AckermannStrategy : public IMotionStrategy {
public:
    /**
     * @brief Construct an AckermannStrategy.
     */
    AckermannStrategy() = default;

    /** @copydoc IMotionStrategy::name */
    std::string name() const override { return "Ackermann"; }

    /** @copydoc IMotionStrategy::computeVelocity */
    Twist computeVelocity(
        const Pose3D& current,
        const Pose3D& goal,
        const MotionParams& params) override;

    /** @copydoc IMotionStrategy::isGoalReached */
    bool isGoalReached(
        const Pose3D& current,
        const Pose3D& goal,
        const MotionParams& params) const override;
};

/**
 * @brief Closed-loop strategy for 3D omnidirectional vehicles (e.g., BlueROV2).
 *
 * Transforms the 3D position error into the vehicle's body frame and commands
 * simultaneous surge (vx), strafe (vy), heave (vz), and yaw rate (wz).
 */
class Holonomic3DStrategy : public IMotionStrategy {
public:
    /**
     * @brief Construct a Holonomic3DStrategy.
     */
    Holonomic3DStrategy() = default;

    /** @copydoc IMotionStrategy::name */
    std::string name() const override { return "Holonomic3D"; }

    /** @copydoc IMotionStrategy::computeVelocity */
    Twist computeVelocity(
        const Pose3D& current,
        const Pose3D& goal,
        const MotionParams& params) override;

    /** @copydoc IMotionStrategy::isGoalReached */
    bool isGoalReached(
        const Pose3D& current,
        const Pose3D& goal,
        const MotionParams& params) const override;
};

/**
 * @brief Mode B closed-loop motion controller supporting blocking and async execution.
 *
 * Drives any IRobot toward relative distances, relative turns, 3D poses, or
 * waypoint sequences using odometry feedback and an IMotionStrategy. Registers
 * with the robot's transport so Ctrl+C cancels active loops cleanly before
 * zeroing commands.
 */
class MotionController {
public:
    /**
     * @brief Construct a MotionController, automatically selecting a strategy from robot.kinematics().
     * @param robot Reference to the controlled robot (must outlive this controller).
     */
    explicit MotionController(IRobot& robot);

    /**
     * @brief Construct a MotionController with an explicit custom motion strategy.
     * @param robot Reference to the controlled robot (must outlive this controller).
     * @param strategy Custom IMotionStrategy instance.
     */
    MotionController(IRobot& robot, std::unique_ptr<IMotionStrategy> strategy);

    /**
     * @brief Cancel any active motion, join any async worker thread, and unregister safe-stop hooks.
     */
    ~MotionController();

    MotionController(const MotionController&) = delete;
    MotionController& operator=(const MotionController&) = delete;

    /**
     * @brief Create the default IMotionStrategy matching a given KinematicsType.
     * @param kinematics Robot kinematic model.
     * @return Owning unique_ptr to DiffDriveStrategy, AckermannStrategy, or Holonomic3DStrategy.
     */
    static std::unique_ptr<IMotionStrategy> createStrategy(KinematicsType kinematics);

    // -------------------------------------------------------------------------
    // Blocking Mode B API
    // -------------------------------------------------------------------------

    /**
     * @brief Drive forward (or backward if negative) by a relative distance in meters.
     * @param distance_m Signed distance along the robot's current heading (meters).
     * @param params Speed, tolerance, and timeout parameters.
     * @return Final MotionResult outcome.
     */
    MotionResult moveDistance(double distance_m, const MotionParams& params = {});

    /**
     * @brief Rotate in place (or along a heading target) by a relative yaw angle in radians.
     * @param angle_rad Signed relative rotation around Z (+CCW, -CW) in radians.
     * @param params Speed, tolerance, and timeout parameters.
     * @return Final MotionResult outcome.
     */
    MotionResult turnAngle(double angle_rad, const MotionParams& params = {});

    /**
     * @brief Navigate in closed loop to an absolute target pose in odometry frame.
     * @param goal Target Pose3D.
     * @param params Speed, tolerance, and timeout parameters.
     * @return Final MotionResult outcome.
     */
    MotionResult goTo(const Pose3D& goal, const MotionParams& params = {});

    /**
     * @brief Sequentially navigate through a list of waypoints in odometry frame.
     * @param waypoints Ordered list of target Pose3D waypoints.
     * @param params Speed, tolerance, and timeout (applied per waypoint or overall).
     * @return Final MotionResult outcome (Succeeded only if all waypoints are reached).
     */
    MotionResult followWaypoints(
        const std::vector<Pose3D>& waypoints,
        const MotionParams& params = {});

    // -------------------------------------------------------------------------
    // Non-Blocking Async Mode B API
    // -------------------------------------------------------------------------

    /**
     * @brief Asynchronously move forward/backward by a relative distance in meters.
     * @param distance_m Signed distance along the robot's current heading (meters).
     * @param params Speed, tolerance, and timeout parameters.
     * @return std::future resolving to the MotionResult upon completion or cancel().
     */
    std::future<MotionResult> moveDistanceAsync(
        double distance_m,
        const MotionParams& params = {});

    /**
     * @brief Asynchronously rotate by a relative yaw angle in radians.
     * @param angle_rad Signed relative rotation around Z (+CCW, -CW) in radians.
     * @param params Speed, tolerance, and timeout parameters.
     * @return std::future resolving to the MotionResult upon completion or cancel().
     */
    std::future<MotionResult> turnAngleAsync(
        double angle_rad,
        const MotionParams& params = {});

    /**
     * @brief Asynchronously navigate to an absolute target pose in odometry frame.
     * @param goal Target Pose3D.
     * @param params Speed, tolerance, and timeout parameters.
     * @return std::future resolving to the MotionResult upon completion or cancel().
     */
    std::future<MotionResult> goToAsync(
        const Pose3D& goal,
        const MotionParams& params = {});

    /**
     * @brief Asynchronously navigate through an ordered list of waypoints.
     * @param waypoints Ordered list of target Pose3D waypoints.
     * @param params Speed, tolerance, and timeout parameters.
     * @return std::future resolving to the MotionResult upon completion or cancel().
     */
    std::future<MotionResult> followWaypointsAsync(
        const std::vector<Pose3D>& waypoints,
        const MotionParams& params = {});

    // -------------------------------------------------------------------------
    // Lifecycle & Strategy Control
    // -------------------------------------------------------------------------

    /**
     * @brief Request immediate cancellation of any active blocking or async motion.
     *
     * Stops the active control loop and calls robot.stop().
     */
    void cancel();

    /**
     * @brief Check whether a blocking or asynchronous motion task is currently running.
     * @return True if a control loop is currently active, false otherwise.
     */
    bool isBusy() const;

    /**
     * @brief Replace the active motion strategy (e.g., after changing robot kinematics).
     * @param strategy New non-null IMotionStrategy instance.
     */
    void setStrategy(std::unique_ptr<IMotionStrategy> strategy);

    /**
     * @brief Access the currently active motion strategy.
     * @return Const reference to the active IMotionStrategy.
     */
    const IMotionStrategy& strategy() const;

private:
    /**
     * @brief Synchronize the active strategy if auto-selected and robot_.kinematics() changed.
     */
    void syncStrategyIfNeeded();

    IRobot& robot_;
    std::unique_ptr<IMotionStrategy> strategy_;
    bool auto_strategy_ = false;
    KinematicsType active_kinematics_ = KinematicsType::DiffDrive;
    uint64_t stop_registration_id_ = 0;
    std::atomic<bool> cancel_requested_{false};
    std::atomic<bool> busy_{false};
    mutable std::mutex task_mutex_;
    std::thread worker_thread_;
};

} // namespace robot_sdk
