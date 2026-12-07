/**
 * @file ackermann_strategy.cpp
 * @brief Closed-loop motion strategy for Ackermann (car-like) steering vehicles.
 */

#include <robot_sdk/motion_controller.hpp>

#include <algorithm>
#include <cmath>

namespace robot_sdk {

namespace {

double normalizeAngle(double angle_rad) {
    return std::atan2(std::sin(angle_rad), std::cos(angle_rad));
}

double clampSym(double value, double max_abs) {
    const double limit = std::max(0.0, max_abs);
    return std::clamp(value, -limit, limit);
}

} // namespace

Twist AckermannStrategy::computeVelocity(
    const Pose3D& current,
    const Pose3D& goal,
    const MotionParams& params) {
    const double dx = goal.position.x - current.position.x;
    const double dy = goal.position.y - current.position.y;
    const double dist = std::hypot(dx, dy);

    const double min_ack = std::max(0.0, params.min_ackermann_linear_speed);
    const double max_lin = std::max(min_ack, params.linear_speed);

    Twist cmd;

    // Position is within tolerance: only continue moving if final yaw alignment is required.
    if (dist <= params.position_tolerance) {
        if (params.match_final_yaw) {
            const double yaw_err = normalizeAngle(goal.yaw() - current.yaw());
            if (std::abs(yaw_err) > params.yaw_tolerance) {
                cmd.angular.z = clampSym(params.kp_angular * yaw_err, params.angular_speed);
                if (std::abs(cmd.angular.z) > 1e-4 && min_ack > 0.0) {
                    cmd.linear.x = min_ack;
                }
            }
        }
        return cmd;
    }

    // Transform planar target error into the vehicle body frame.
    const double yaw = current.yaw();
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double dx_body = c * dx + s * dy;
    const double dy_body = -s * dx + c * dy;

    const double speed = std::clamp(params.kp_linear * dist, min_ack, max_lin);

    // Small reverse deadband prevents forward/reverse chatter around dx_body == 0.
    if (dx_body >= -0.05) {
        // Target is in front (or slightly lateral): drive forward and steer toward it.
        const double alpha = std::atan2(dy_body, dx_body);
        cmd.linear.x = speed;
        cmd.angular.z = clampSym(params.kp_angular * alpha, params.angular_speed);
    } else {
        // Target is behind the vehicle: execute a reversing arc.
        // atan2(-dy_body, -dx_body) gives the yaw rate sign that swings the tail (-X) toward the target.
        const double beta = std::atan2(-dy_body, -dx_body);
        cmd.linear.x = -speed;
        cmd.angular.z = clampSym(params.kp_angular * beta, params.angular_speed);
    }

    // Hard invariant: never command non-zero angular velocity with zero linear velocity.
    if (std::abs(cmd.angular.z) > 1e-4 && min_ack > 0.0 && std::abs(cmd.linear.x) < min_ack) {
        cmd.linear.x = (cmd.linear.x < 0.0) ? -min_ack : min_ack;
    }

    return cmd;
}

bool AckermannStrategy::isGoalReached(
    const Pose3D& current,
    const Pose3D& goal,
    const MotionParams& params) const {
    const double dx = goal.position.x - current.position.x;
    const double dy = goal.position.y - current.position.y;
    const double dist = std::hypot(dx, dy);

    if (dist > params.position_tolerance) {
        return false;
    }
    if (!params.match_final_yaw) {
        return true;
    }
    const double yaw_err = std::abs(normalizeAngle(goal.yaw() - current.yaw()));
    return yaw_err <= params.yaw_tolerance;
}

} // namespace robot_sdk
