/**
 * @file diff_drive_strategy.cpp
 * @brief Closed-loop proportional motion strategy for differential-drive robots.
 */

#include <robot_sdk/motion_controller.hpp>

#include <algorithm>
#include <cmath>

namespace robot_sdk {

namespace {

constexpr double kRotateInPlaceThresholdRad = 0.5; // ~28.6 deg

double normalizeAngle(double angle_rad) {
    return std::atan2(std::sin(angle_rad), std::cos(angle_rad));
}

double clampSym(double value, double max_abs) {
    const double limit = std::max(0.0, max_abs);
    return std::clamp(value, -limit, limit);
}

} // namespace

Twist DiffDriveStrategy::computeVelocity(
    const Pose3D& current,
    const Pose3D& goal,
    const MotionParams& params) {
    const double dx = goal.position.x - current.position.x;
    const double dy = goal.position.y - current.position.y;
    const double dist = std::hypot(dx, dy);

    Twist cmd;

    // Once inside position_tolerance, only align final heading if requested.
    if (dist <= params.position_tolerance) {
        if (params.match_final_yaw) {
            const double yaw_err = normalizeAngle(goal.yaw() - current.yaw());
            if (std::abs(yaw_err) > params.yaw_tolerance) {
                cmd.angular.z = clampSym(params.kp_angular * yaw_err, params.angular_speed);
            }
        }
        return cmd;
    }

    const double target_heading = std::atan2(dy, dx);
    const double heading_err = normalizeAngle(target_heading - current.yaw());

    cmd.angular.z = clampSym(params.kp_angular * heading_err, params.angular_speed);

    // Rotate in place when heading error is large; otherwise drive forward while
    // smoothly decelerating as distance shrinks or heading error increases.
    if (std::abs(heading_err) > kRotateInPlaceThresholdRad) {
        cmd.linear.x = 0.0;
    } else {
        const double max_lin = std::max(0.0, params.linear_speed);
        const double raw_vx = params.kp_linear * dist * std::cos(heading_err);
        cmd.linear.x = std::clamp(raw_vx, 0.0, max_lin);
    }

    return cmd;
}

bool DiffDriveStrategy::isGoalReached(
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
