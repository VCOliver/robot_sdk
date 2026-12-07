/**
 * @file holonomic3d_strategy.cpp
 * @brief Closed-loop 3D omnidirectional motion strategy (surge, strafe, heave, yaw).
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

Twist Holonomic3DStrategy::computeVelocity(
    const Pose3D& current,
    const Pose3D& goal,
    const MotionParams& params) {
    const double dx = goal.position.x - current.position.x;
    const double dy = goal.position.y - current.position.y;
    const double dz = goal.position.z - current.position.z;

    // Rotate horizontal error from world/odom frame into vehicle body frame.
    const double yaw = current.yaw();
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    const double dx_body = c * dx + s * dy;
    const double dy_body = -s * dx + c * dy;

    const double max_lin = std::max(0.0, params.linear_speed);
    double vx = params.kp_linear * dx_body;
    double vy = params.kp_linear * dy_body;

    // Preserve planar travel direction when saturating (vx, vy) to linear_speed.
    const double planar_speed = std::hypot(vx, vy);
    if (planar_speed > max_lin && planar_speed > 1e-9) {
        const double scale = max_lin / planar_speed;
        vx *= scale;
        vy *= scale;
    } else if (max_lin == 0.0) {
        vx = 0.0;
        vy = 0.0;
    }

    Twist cmd;
    cmd.linear.x = vx;
    cmd.linear.y = vy;
    cmd.linear.z = clampSym(params.kp_z * dz, max_lin);

    if (params.match_final_yaw) {
        const double yaw_err = normalizeAngle(goal.yaw() - yaw);
        cmd.angular.z = clampSym(params.kp_angular * yaw_err, params.angular_speed);
    }

    return cmd;
}

bool Holonomic3DStrategy::isGoalReached(
    const Pose3D& current,
    const Pose3D& goal,
    const MotionParams& params) const {
    if (current.distanceTo(goal) > params.position_tolerance) {
        return false;
    }
    if (!params.match_final_yaw) {
        return true;
    }
    const double yaw_err = std::abs(normalizeAngle(goal.yaw() - current.yaw()));
    return yaw_err <= params.yaw_tolerance;
}

} // namespace robot_sdk
