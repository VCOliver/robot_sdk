/**
 * @file motion_controller.cpp
 * @brief Mode B closed-loop MotionController implementation (blocking + async).
 */

#include <robot_sdk/motion_controller.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <utility>

namespace robot_sdk {

namespace {

constexpr double kPi = 3.14159265358979323846;

double normalizeAngle(double angle_rad) {
    return std::atan2(std::sin(angle_rad), std::cos(angle_rad));
}

bool isValidParams(const MotionParams& params) {
    return std::isfinite(params.control_rate_hz) && params.control_rate_hz > 0.0 &&
           std::isfinite(params.linear_speed) && params.linear_speed >= 0.0 &&
           std::isfinite(params.angular_speed) && params.angular_speed >= 0.0 &&
           std::isfinite(params.position_tolerance) && params.position_tolerance > 0.0 &&
           std::isfinite(params.yaw_tolerance) && params.yaw_tolerance > 0.0 &&
           std::isfinite(params.timeout_sec) &&
           std::isfinite(params.min_ackermann_linear_speed) && params.min_ackermann_linear_speed >= 0.0 &&
           std::isfinite(params.kp_linear) && std::isfinite(params.kp_angular) &&
           std::isfinite(params.kp_z);
}

bool isValidPose(const Pose3D& pose) {
    if (!std::isfinite(pose.position.x) ||
        !std::isfinite(pose.position.y) ||
        !std::isfinite(pose.position.z) ||
        !std::isfinite(pose.orientation.x) ||
        !std::isfinite(pose.orientation.y) ||
        !std::isfinite(pose.orientation.z) ||
        !std::isfinite(pose.orientation.w)) {
        return false;
    }
    const double q_norm_sq =
        pose.orientation.x * pose.orientation.x +
        pose.orientation.y * pose.orientation.y +
        pose.orientation.z * pose.orientation.z +
        pose.orientation.w * pose.orientation.w;
    return q_norm_sq > 1e-12;
}

std::chrono::steady_clock::time_point makeDeadline(double timeout_sec) {
    const auto dur = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(timeout_sec));
    return std::chrono::steady_clock::now() + dur;
}

struct BusyGuard {
    std::atomic<bool>& flag;
    ~BusyGuard() { flag.store(false); }
};

void cancelAndJoinWorker(
    std::thread& worker_thread,
    std::atomic<bool>& cancel_requested) {
    if (worker_thread.joinable()) {
        cancel_requested.store(true);
        worker_thread.join();
    }
}

template <typename Fn>
MotionResult runBlocking(
    std::mutex& task_mutex,
    std::thread& worker_thread,
    std::atomic<bool>& cancel_requested,
    std::atomic<bool>& busy,
    Fn&& fn) {
    std::lock_guard<std::mutex> lock(task_mutex);
    cancelAndJoinWorker(worker_thread, cancel_requested);
    cancel_requested.store(false);
    busy.store(true);
    BusyGuard guard{busy};
    return fn();
}

template <typename Fn>
std::future<MotionResult> runAsync(
    std::mutex& task_mutex,
    std::thread& worker_thread,
    std::atomic<bool>& cancel_requested,
    std::atomic<bool>& busy,
    Fn&& fn) {
    std::lock_guard<std::mutex> lock(task_mutex);
    cancelAndJoinWorker(worker_thread, cancel_requested);
    cancel_requested.store(false);
    busy.store(true);

    std::packaged_task<MotionResult()> task(
        [&busy, work = std::forward<Fn>(fn)]() mutable -> MotionResult {
            BusyGuard guard{busy};
            return work();
        });
    std::future<MotionResult> fut = task.get_future();
    worker_thread = std::thread(std::move(task));
    return fut;
}

} // namespace

MotionController::MotionController(IRobot& robot)
    : robot_(robot),
      strategy_(createStrategy(robot.kinematics())),
      auto_strategy_(true),
      active_kinematics_(robot.kinematics()) {
    stop_registration_id_ = robot_.transport().registerRobot([this]() {
        cancel();
    });
}

MotionController::MotionController(IRobot& robot, std::unique_ptr<IMotionStrategy> strategy)
    : robot_(robot),
      strategy_(std::move(strategy)),
      auto_strategy_(false),
      active_kinematics_(robot.kinematics()) {
    if (!strategy_) {
        throw std::invalid_argument("MotionController requires a non-null IMotionStrategy");
    }
    stop_registration_id_ = robot_.transport().registerRobot([this]() {
        cancel();
    });
}

MotionController::~MotionController() {
    if (stop_registration_id_ != 0) {
        robot_.transport().unregisterRobot(stop_registration_id_);
        stop_registration_id_ = 0;
    }
    cancel();

    std::lock_guard<std::mutex> lock(task_mutex_);
    if (worker_thread_.joinable()) {
        worker_thread_.join();
    }
}

std::unique_ptr<IMotionStrategy> MotionController::createStrategy(KinematicsType kinematics) {
    switch (kinematics) {
        case KinematicsType::DiffDrive:
            return std::make_unique<DiffDriveStrategy>();
        case KinematicsType::Ackermann:
            return std::make_unique<AckermannStrategy>();
        case KinematicsType::Holonomic3D:
            return std::make_unique<Holonomic3DStrategy>();
    }
    return std::make_unique<DiffDriveStrategy>();
}

void MotionController::cancel() {
    cancel_requested_.store(true);
    robot_.stop();
}

bool MotionController::isBusy() const {
    return busy_.load();
}

void MotionController::setStrategy(std::unique_ptr<IMotionStrategy> strategy) {
    if (!strategy) {
        throw std::invalid_argument("MotionController::setStrategy requires a non-null strategy");
    }
    std::lock_guard<std::mutex> lock(task_mutex_);
    if (worker_thread_.joinable()) {
        if (busy_.load()) {
            cancel_requested_.store(true);
        }
        worker_thread_.join();
    }
    auto_strategy_ = false;
    strategy_ = std::move(strategy);
}

void MotionController::syncStrategyIfNeeded() {
    if (!auto_strategy_) {
        return;
    }
    const KinematicsType current_kinematics = robot_.kinematics();
    if (current_kinematics != active_kinematics_ || !strategy_) {
        active_kinematics_ = current_kinematics;
        strategy_ = createStrategy(active_kinematics_);
        strategy_->reset();
    }
}

const IMotionStrategy& MotionController::strategy() const {
    return *strategy_;
}

namespace {

bool sleepOrCancelled(
    std::chrono::duration<double> period,
    const std::atomic<bool>& cancel_requested,
    const ITransport& transport) {
    using namespace std::chrono_literals;
    const auto end_time = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);

    while (true) {
        if (cancel_requested.load() || transport.isShutdownRequested()) {
            return true;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now >= end_time) {
            return false;
        }
        const auto remaining = end_time - now;
        std::this_thread::sleep_for(remaining < 10ms ? remaining : 10ms);
    }
}

MotionResult executeGoToLoop(
    IRobot& robot,
    const std::function<IMotionStrategy&()>& get_strategy,
    const Pose3D& goal,
    const MotionParams& params,
    const std::atomic<bool>& cancel_requested,
    const std::chrono::steady_clock::time_point* deadline) {
    const auto period = std::chrono::duration<double>(1.0 / params.control_rate_hz);
    IMotionStrategy* active_strategy = &get_strategy();
    active_strategy->reset();

    while (true) {
        if (cancel_requested.load() || robot.transport().isShutdownRequested()) {
            robot.stop();
            return MotionResult::Cancelled;
        }

        const std::optional<Odometry> odom = robot.getOdometry();
        if (!odom.has_value()) {
            robot.stop();
            return MotionResult::NoOdometry;
        }

        IMotionStrategy& strategy = get_strategy();
        if (&strategy != active_strategy) {
            active_strategy = &strategy;
            active_strategy->reset();
        }

        if (strategy.isGoalReached(odom->pose, goal, params)) {
            robot.stop();
            return MotionResult::Succeeded;
        }

        if (deadline != nullptr && std::chrono::steady_clock::now() >= *deadline) {
            robot.stop();
            return MotionResult::TimedOut;
        }

        const Twist cmd = strategy.computeVelocity(odom->pose, goal, params);
        robot.setVelocity(cmd);

        if (sleepOrCancelled(period, cancel_requested, robot.transport())) {
            robot.stop();
            return MotionResult::Cancelled;
        }
    }
}

MotionResult executeReverseDiffDriveDistanceLoop(
    IRobot& robot,
    const Pose3D& goal,
    const MotionParams& params,
    const std::atomic<bool>& cancel_requested,
    const std::chrono::steady_clock::time_point* deadline) {
    const auto period = std::chrono::duration<double>(1.0 / params.control_rate_hz);
    const double max_lin = std::max(0.0, params.linear_speed);
    const double max_ang = std::max(0.0, params.angular_speed);

    while (true) {
        if (cancel_requested.load() || robot.transport().isShutdownRequested()) {
            robot.stop();
            return MotionResult::Cancelled;
        }

        const std::optional<Odometry> odom = robot.getOdometry();
        if (!odom.has_value()) {
            robot.stop();
            return MotionResult::NoOdometry;
        }

        const double dx = goal.position.x - odom->pose.position.x;
        const double dy = goal.position.y - odom->pose.position.y;
        const double dist = std::hypot(dx, dy);

        if (dist <= params.position_tolerance) {
            robot.stop();
            return MotionResult::Succeeded;
        }

        if (deadline != nullptr && std::chrono::steady_clock::now() >= *deadline) {
            robot.stop();
            return MotionResult::TimedOut;
        }

        const double yaw = odom->pose.yaw();
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        const double dx_body = c * dx + s * dy;
        const double dy_body = -s * dx + c * dy;

        Twist cmd;
        if (dx_body < -1e-6) {
            cmd.linear.x = -std::clamp(params.kp_linear * std::abs(dx_body), 0.0, max_lin);
            const double rear_err = std::atan2(-dy_body, -dx_body);
            cmd.angular.z = std::clamp(params.kp_angular * rear_err, -max_ang, max_ang);
        } else {
            cmd.linear.x = std::clamp(params.kp_linear * dx_body, 0.0, max_lin);
            cmd.angular.z = 0.0;
        }

        robot.setVelocity(cmd);

        if (sleepOrCancelled(period, cancel_requested, robot.transport())) {
            robot.stop();
            return MotionResult::Cancelled;
        }
    }
}

MotionResult executeAckermannDistanceLoop(
    IRobot& robot,
    const Pose3D& start,
    double distance_m,
    const MotionParams& params,
    const std::atomic<bool>& cancel_requested,
    const std::chrono::steady_clock::time_point* deadline) {
    const auto period = std::chrono::duration<double>(1.0 / params.control_rate_hz);
    const double dir = (distance_m >= 0.0) ? 1.0 : -1.0;
    const double target_dist = std::abs(distance_m);
    const double start_yaw = start.yaw();
    const double ux = std::cos(start_yaw);
    const double uy = std::sin(start_yaw);
    const double min_ack = std::max(0.0, params.min_ackermann_linear_speed);
    const double max_lin = std::max(min_ack, params.linear_speed);
    const double max_ang = std::max(0.0, params.angular_speed);

    while (true) {
        if (cancel_requested.load() || robot.transport().isShutdownRequested()) {
            robot.stop();
            return MotionResult::Cancelled;
        }

        const std::optional<Odometry> odom = robot.getOdometry();
        if (!odom.has_value()) {
            robot.stop();
            return MotionResult::NoOdometry;
        }

        const double dx = odom->pose.position.x - start.position.x;
        const double dy = odom->pose.position.y - start.position.y;
        const double progress = dir * (dx * ux + dy * uy);
        const double remaining = target_dist - progress;

        if (remaining <= params.position_tolerance) {
            robot.stop();
            return MotionResult::Succeeded;
        }

        if (deadline != nullptr && std::chrono::steady_clock::now() >= *deadline) {
            robot.stop();
            return MotionResult::TimedOut;
        }

        const double speed = std::clamp(params.kp_linear * remaining, min_ack, max_lin);
        const double yaw_err = normalizeAngle(start_yaw - odom->pose.yaw());
        const double wz = std::clamp(params.kp_angular * yaw_err, -max_ang, max_ang);

        Twist cmd;
        cmd.linear.x = dir * speed;
        cmd.angular.z = wz;
        robot.setVelocity(cmd);

        if (sleepOrCancelled(period, cancel_requested, robot.transport())) {
            robot.stop();
            return MotionResult::Cancelled;
        }
    }
}

MotionResult executeMoveDistance(
    IRobot& robot,
    const std::function<IMotionStrategy&()>& get_strategy,
    double distance_m,
    const MotionParams& params,
    const std::atomic<bool>& cancel_requested) {
    if (!std::isfinite(distance_m) || !isValidParams(params)) {
        return MotionResult::InvalidGoal;
    }
    if (cancel_requested.load() || robot.transport().isShutdownRequested()) {
        robot.stop();
        return MotionResult::Cancelled;
    }

    (void)get_strategy();

    const std::optional<Odometry> start_odom = robot.getOdometry();
    if (!start_odom.has_value()) {
        return MotionResult::NoOdometry;
    }

    const Pose3D& start = start_odom->pose;
    const double start_yaw = start.yaw();
    Pose3D goal = start;
    goal.position.x = start.position.x + distance_m * std::cos(start_yaw);
    goal.position.y = start.position.y + distance_m * std::sin(start_yaw);

    MotionParams drive_params = params;
    drive_params.match_final_yaw = false;

    std::chrono::steady_clock::time_point deadline_val;
    const std::chrono::steady_clock::time_point* deadline = nullptr;
    if (params.timeout_sec > 0.0) {
        deadline_val = makeDeadline(params.timeout_sec);
        deadline = &deadline_val;
    }

    if (robot.kinematics() == KinematicsType::Ackermann) {
        return executeAckermannDistanceLoop(
            robot, start, distance_m, drive_params, cancel_requested, deadline);
    }

    if (distance_m < 0.0 && robot.kinematics() == KinematicsType::DiffDrive) {
        return executeReverseDiffDriveDistanceLoop(
            robot, goal, drive_params, cancel_requested, deadline);
    }

    return executeGoToLoop(robot, get_strategy, goal, drive_params, cancel_requested, deadline);
}

MotionResult executeTurnAngle(
    IRobot& robot,
    const std::function<IMotionStrategy&()>& get_strategy,
    double angle_rad,
    const MotionParams& params,
    const std::atomic<bool>& cancel_requested) {
    if (!std::isfinite(angle_rad) || !isValidParams(params)) {
        return MotionResult::InvalidGoal;
    }
    if (cancel_requested.load() || robot.transport().isShutdownRequested()) {
        robot.stop();
        return MotionResult::Cancelled;
    }

    const std::optional<Odometry> start_odom = robot.getOdometry();
    if (!start_odom.has_value()) {
        return MotionResult::NoOdometry;
    }

    MotionParams turn_params = params;
    turn_params.match_final_yaw = true;

    std::chrono::steady_clock::time_point deadline_val;
    const std::chrono::steady_clock::time_point* deadline = nullptr;
    if (params.timeout_sec > 0.0) {
        deadline_val = makeDeadline(params.timeout_sec);
        deadline = &deadline_val;
    }

    const auto period = std::chrono::duration<double>(1.0 / params.control_rate_hz);
    IMotionStrategy* active_strategy = &get_strategy();
    active_strategy->reset();

    // Track unwrapped accumulated rotation so multi-turn or >pi rotations stay unambiguous.
    double prev_yaw = start_odom->pose.yaw();
    double accumulated = 0.0;

    while (true) {
        if (cancel_requested.load() || robot.transport().isShutdownRequested()) {
            robot.stop();
            return MotionResult::Cancelled;
        }

        const std::optional<Odometry> odom = robot.getOdometry();
        if (!odom.has_value()) {
            robot.stop();
            return MotionResult::NoOdometry;
        }

        IMotionStrategy& strategy = get_strategy();
        if (&strategy != active_strategy) {
            active_strategy = &strategy;
            active_strategy->reset();
        }

        const double cur_yaw = odom->pose.yaw();
        accumulated += normalizeAngle(cur_yaw - prev_yaw);
        prev_yaw = cur_yaw;

        const double remaining = angle_rad - accumulated;
        if (std::abs(remaining) <= turn_params.yaw_tolerance) {
            robot.stop();
            return MotionResult::Succeeded;
        }

        if (deadline != nullptr && std::chrono::steady_clock::now() >= *deadline) {
            robot.stop();
            return MotionResult::TimedOut;
        }

        // Feed a local step target within [-pi/2, +pi/2] so the strategy always rotates
        // in the requested direction and decelerates smoothly near completion.
        const double step_err = std::clamp(remaining, -0.5 * kPi, 0.5 * kPi);
        Pose3D step_goal = odom->pose;
        step_goal.orientation = Quaternion::fromYaw(cur_yaw + step_err);

        const Twist cmd = strategy.computeVelocity(odom->pose, step_goal, turn_params);
        robot.setVelocity(cmd);

        if (sleepOrCancelled(period, cancel_requested, robot.transport())) {
            robot.stop();
            return MotionResult::Cancelled;
        }
    }
}

MotionResult executeGoTo(
    IRobot& robot,
    const std::function<IMotionStrategy&()>& get_strategy,
    const Pose3D& goal,
    const MotionParams& params,
    const std::atomic<bool>& cancel_requested) {
    if (!isValidPose(goal) || !isValidParams(params)) {
        return MotionResult::InvalidGoal;
    }
    if (cancel_requested.load() || robot.transport().isShutdownRequested()) {
        robot.stop();
        return MotionResult::Cancelled;
    }

    std::chrono::steady_clock::time_point deadline_val;
    const std::chrono::steady_clock::time_point* deadline = nullptr;
    if (params.timeout_sec > 0.0) {
        deadline_val = makeDeadline(params.timeout_sec);
        deadline = &deadline_val;
    }

    return executeGoToLoop(robot, get_strategy, goal, params, cancel_requested, deadline);
}

MotionResult executeFollowWaypoints(
    IRobot& robot,
    const std::function<IMotionStrategy&()>& get_strategy,
    const std::vector<Pose3D>& waypoints,
    const MotionParams& params,
    const std::atomic<bool>& cancel_requested) {
    if (waypoints.empty() || !isValidParams(params)) {
        return MotionResult::InvalidGoal;
    }
    for (const Pose3D& wp : waypoints) {
        if (!isValidPose(wp)) {
            return MotionResult::InvalidGoal;
        }
    }
    if (cancel_requested.load() || robot.transport().isShutdownRequested()) {
        robot.stop();
        return MotionResult::Cancelled;
    }
    if (!robot.getOdometry().has_value()) {
        return MotionResult::NoOdometry;
    }

    std::chrono::steady_clock::time_point deadline_val;
    const std::chrono::steady_clock::time_point* deadline = nullptr;
    if (params.timeout_sec > 0.0) {
        deadline_val = makeDeadline(params.timeout_sec);
        deadline = &deadline_val;
    }

    for (const Pose3D& wp : waypoints) {
        const MotionResult res = executeGoToLoop(
            robot, get_strategy, wp, params, cancel_requested, deadline);
        if (res != MotionResult::Succeeded) {
            return res;
        }
    }
    return MotionResult::Succeeded;
}

} // namespace

MotionResult MotionController::moveDistance(double distance_m, const MotionParams& params) {
    return runBlocking(task_mutex_, worker_thread_, cancel_requested_, busy_, [&]() {
        return executeMoveDistance(
            robot_,
            [this]() -> IMotionStrategy& {
                syncStrategyIfNeeded();
                return *strategy_;
            },
            distance_m,
            params,
            cancel_requested_);
    });
}

MotionResult MotionController::turnAngle(double angle_rad, const MotionParams& params) {
    return runBlocking(task_mutex_, worker_thread_, cancel_requested_, busy_, [&]() {
        return executeTurnAngle(
            robot_,
            [this]() -> IMotionStrategy& {
                syncStrategyIfNeeded();
                return *strategy_;
            },
            angle_rad,
            params,
            cancel_requested_);
    });
}

MotionResult MotionController::goTo(const Pose3D& goal, const MotionParams& params) {
    return runBlocking(task_mutex_, worker_thread_, cancel_requested_, busy_, [&]() {
        return executeGoTo(
            robot_,
            [this]() -> IMotionStrategy& {
                syncStrategyIfNeeded();
                return *strategy_;
            },
            goal,
            params,
            cancel_requested_);
    });
}

MotionResult MotionController::followWaypoints(
    const std::vector<Pose3D>& waypoints,
    const MotionParams& params) {
    return runBlocking(task_mutex_, worker_thread_, cancel_requested_, busy_, [&]() {
        return executeFollowWaypoints(
            robot_,
            [this]() -> IMotionStrategy& {
                syncStrategyIfNeeded();
                return *strategy_;
            },
            waypoints,
            params,
            cancel_requested_);
    });
}

std::future<MotionResult> MotionController::moveDistanceAsync(
    double distance_m,
    const MotionParams& params) {
    return runAsync(task_mutex_, worker_thread_, cancel_requested_, busy_,
        [this, distance_m, params]() {
            return executeMoveDistance(
                robot_,
                [this]() -> IMotionStrategy& {
                    syncStrategyIfNeeded();
                    return *strategy_;
                },
                distance_m,
                params,
                cancel_requested_);
        });
}

std::future<MotionResult> MotionController::turnAngleAsync(
    double angle_rad,
    const MotionParams& params) {
    return runAsync(task_mutex_, worker_thread_, cancel_requested_, busy_,
        [this, angle_rad, params]() {
            return executeTurnAngle(
                robot_,
                [this]() -> IMotionStrategy& {
                    syncStrategyIfNeeded();
                    return *strategy_;
                },
                angle_rad,
                params,
                cancel_requested_);
        });
}

std::future<MotionResult> MotionController::goToAsync(
    const Pose3D& goal,
    const MotionParams& params) {
    return runAsync(task_mutex_, worker_thread_, cancel_requested_, busy_,
        [this, goal, params]() {
            return executeGoTo(
                robot_,
                [this]() -> IMotionStrategy& {
                    syncStrategyIfNeeded();
                    return *strategy_;
                },
                goal,
                params,
                cancel_requested_);
        });
}

std::future<MotionResult> MotionController::followWaypointsAsync(
    const std::vector<Pose3D>& waypoints,
    const MotionParams& params) {
    return runAsync(task_mutex_, worker_thread_, cancel_requested_, busy_,
        [this, waypoints, params]() {
            return executeFollowWaypoints(
                robot_,
                [this]() -> IMotionStrategy& {
                    syncStrategyIfNeeded();
                    return *strategy_;
                },
                waypoints,
                params,
                cancel_requested_);
        });
}

} // namespace robot_sdk
