/**
 * @file types.hpp
 * @brief Pure C++17 domain types for the robot_sdk library.
 *
 * This file defines geometry, sensor, kinematic, and motion-control data
 * structures with zero ROS 2 header dependencies.
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

/**
 * @namespace robot_sdk
 * @brief Root namespace for the ROS-agnostic C++17 robotics SDK.
 */
namespace robot_sdk {

/**
 * @brief 3D Cartesian vector used for positions, linear velocities, and accelerations.
 */
struct Vec3 {
    double x = 0.0; /**< X component (meters, m/s, or m/s^2). */
    double y = 0.0; /**< Y component (meters, m/s, or m/s^2). */
    double z = 0.0; /**< Z component (meters, m/s, or m/s^2). */

    /**
     * @brief Compute the Euclidean norm (magnitude) of this vector.
     * @return Vector length sqrt(x^2 + y^2 + z^2).
     */
    double norm() const {
        return std::sqrt(x * x + y * y + z * z);
    }
};

/**
 * @brief Unit quaternion representing a 3D orientation (Hamilton convention).
 *
 * Defaults to the identity orientation (x=0, y=0, z=0, w=1).
 */
struct Quaternion {
    double x = 0.0; /**< Imaginary i component. */
    double y = 0.0; /**< Imaginary j component. */
    double z = 0.0; /**< Imaginary k component. */
    double w = 1.0; /**< Scalar real component. */

    /**
     * @brief Extract the roll angle (rotation around X axis) in radians.
     * @return Roll angle in [-pi, pi] radians.
     */
    double roll() const {
        const double sinr_cosp = 2.0 * (w * x + y * z);
        const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
        return std::atan2(sinr_cosp, cosr_cosp);
    }

    /**
     * @brief Extract the pitch angle (rotation around Y axis) in radians.
     * @return Pitch angle in [-pi/2, pi/2] radians.
     */
    double pitch() const {
        const double sinp = 2.0 * (w * y - z * x);
        if (std::abs(sinp) >= 1.0) {
            return std::copysign(1.5707963267948966, sinp);
        }
        return std::asin(sinp);
    }

    /**
     * @brief Extract the yaw angle (heading around Z axis) in radians.
     * @return Yaw angle in [-pi, pi] radians.
     */
    double yaw() const {
        const double siny_cosp = 2.0 * (w * z + x * y);
        const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
        return std::atan2(siny_cosp, cosy_cosp);
    }

    /**
     * @brief Create a planar yaw-only quaternion from an angle in radians.
     * @param yaw_rad Desired heading angle around the Z axis in radians.
     * @return Unit quaternion representing a pure yaw rotation.
     */
    static Quaternion fromYaw(double yaw_rad) {
        const double half = 0.5 * yaw_rad;
        return Quaternion{0.0, 0.0, std::sin(half), std::cos(half)};
    }
};

/**
 * @brief 3D pose combining a Cartesian position and a quaternion orientation.
 */
struct Pose3D {
    Vec3 position;          /**< Position (x, y, z) in meters. */
    Quaternion orientation; /**< Orientation as a unit quaternion. */

    /**
     * @brief Convenience accessor for the heading angle (yaw) in radians.
     * @return Yaw angle in [-pi, pi] radians.
     */
    double yaw() const {
        return orientation.yaw();
    }

    /**
     * @brief Compute the 3D Euclidean distance from this pose to another pose.
     * @param other Target pose to measure distance to.
     * @return Euclidean distance in meters.
     */
    double distanceTo(const Pose3D& other) const {
        const double dx = other.position.x - position.x;
        const double dy = other.position.y - position.y;
        const double dz = other.position.z - position.z;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    }

    /**
     * @brief Construct a planar (2D) pose from X, Y coordinates and yaw angle.
     * @param x X coordinate in meters.
     * @param y Y coordinate in meters.
     * @param yaw_rad Heading angle around Z in radians (default 0.0).
     * @return Pose3D located at (x, y, 0) with the given yaw.
     */
    static Pose3D from2D(double x, double y, double yaw_rad = 0.0) {
        return Pose3D{Vec3{x, y, 0.0}, Quaternion::fromYaw(yaw_rad)};
    }
};

/**
 * @brief Velocity command or measurement in body frame (linear + angular).
 */
struct Twist {
    Vec3 linear;  /**< Linear velocity (vx, vy, vz) in m/s. */
    Vec3 angular; /**< Angular velocity (wx, wy, wz) in rad/s. */
};

/**
 * @brief Robot odometry estimate combining pose and body-frame twist.
 */
struct Odometry {
    double timestamp_sec = 0.0;   /**< Message timestamp in seconds. */
    std::string frame_id;         /**< Reference coordinate frame (e.g., "odom"). */
    std::string child_frame_id;   /**< Robot base frame (e.g., "base_link"). */
    Pose3D pose;                  /**< Estimated 3D pose in frame_id. */
    Twist twist;                  /**< Estimated 3D velocity in child_frame_id. */
};

/**
 * @brief Planar 2D laser scan or 360-degree sonar scan measurement.
 */
struct LaserScan {
    double timestamp_sec = 0.0;     /**< Scan timestamp in seconds. */
    std::string frame_id;           /**< Sensor coordinate frame. */
    float angle_min = 0.0f;         /**< Start angle of the scan (rad). */
    float angle_max = 0.0f;         /**< End angle of the scan (rad). */
    float angle_increment = 0.0f;   /**< Angular step between rays (rad). */
    float time_increment = 0.0f;    /**< Time between consecutive measurements (s). */
    float scan_time = 0.0f;         /**< Total time between scans (s). */
    float range_min = 0.0f;         /**< Minimum valid sensor range (m). */
    float range_max = 0.0f;         /**< Maximum valid sensor range (m). */
    std::vector<float> ranges;      /**< Measured range values in meters. */
    std::vector<float> intensities; /**< Optional intensity values. */

    /**
     * @brief Find the smallest valid finite range reading in this scan.
     *
     * Ignores NaN/Inf values and readings outside [range_min, range_max] when
     * positive bounds are configured.
     *
     * @return Minimum valid range in meters, or +infinity if no valid rays exist.
     */
    float minRange() const {
        float best = std::numeric_limits<float>::infinity();
        for (float r : ranges) {
            if (!std::isfinite(r)) {
                continue;
            }
            if (range_min > 0.0f && r < range_min) {
                continue;
            }
            if (range_max > 0.0f && r > range_max) {
                continue;
            }
            if (r < best) {
                best = r;
            }
        }
        return best;
    }
};

/**
 * @brief Inertial Measurement Unit (IMU) data sample.
 */
struct ImuData {
    double timestamp_sec = 0.0; /**< Measurement timestamp in seconds. */
    std::string frame_id;       /**< IMU sensor frame. */
    Quaternion orientation;     /**< Fused orientation estimate. */
    Vec3 angular_velocity;      /**< Gyroscope angular velocity in rad/s. */
    Vec3 linear_acceleration;   /**< Accelerometer linear acceleration in m/s^2. */
};

/**
 * @brief Raw camera image frame (RGB, BGR, depth, or grayscale).
 */
struct ImageData {
    double timestamp_sec = 0.0;   /**< Capture timestamp in seconds. */
    std::string frame_id;         /**< Camera optical frame. */
    uint32_t width = 0;           /**< Image width in pixels. */
    uint32_t height = 0;          /**< Image height in pixels. */
    uint32_t step = 0;            /**< Full row length in bytes. */
    std::string encoding;         /**< Pixel encoding (e.g., "rgb8", "bgr8", "16UC1"). */
    bool is_bigendian = false;    /**< Endianness flag for multi-byte pixels. */
    std::vector<uint8_t> data;    /**< Raw pixel buffer. */
};

/**
 * @brief Joint state snapshot for manipulators or articulated mechanisms.
 */
struct JointState {
    double timestamp_sec = 0.0;      /**< Sample timestamp in seconds. */
    std::vector<std::string> names;  /**< Joint names matching positions/velocities/efforts. */
    std::vector<double> positions;   /**< Joint positions (rad or m). */
    std::vector<double> velocities;  /**< Joint velocities (rad/s or m/s). */
    std::vector<double> efforts;     /**< Joint torques or forces (N*m or N). */
};

/**
 * @brief Supported robot kinematic models for closed-loop motion strategies.
 */
enum class KinematicsType {
    DiffDrive,  /**< Differential drive / skid-steer (can rotate in place). */
    Ackermann,  /**< Car-like steering (requires non-zero forward/reverse speed to turn). */
    Holonomic3D /**< Omnidirectional 3D vehicle (surge, strafe, heave, and yaw). */
};

/**
 * @brief Convert a KinematicsType enum value to a human-readable string.
 * @param type Kinematic model enum value.
 * @return Null-terminated string literal naming the kinematics type.
 */
inline const char* toString(KinematicsType type) {
    switch (type) {
        case KinematicsType::DiffDrive:   return "DiffDrive";
        case KinematicsType::Ackermann:   return "Ackermann";
        case KinematicsType::Holonomic3D: return "Holonomic3D";
    }
    return "Unknown";
}

/**
 * @brief Outcome status returned by blocking and asynchronous motion commands.
 */
enum class MotionResult {
    Succeeded,  /**< Target pose, distance, or angle was reached within tolerance. */
    Cancelled,  /**< Motion was aborted by cancel() or transport shutdown. */
    TimedOut,   /**< Goal was not reached before MotionParams::timeout_sec elapsed. */
    NoOdometry, /**< Robot has not received any odometry data to close the loop. */
    InvalidGoal /**< Goal or motion parameters were invalid (e.g., NaN, non-positive rate). */
};

/**
 * @brief Convert a MotionResult enum value to a human-readable string.
 * @param result Motion execution outcome.
 * @return Null-terminated string literal describing the outcome.
 */
inline const char* toString(MotionResult result) {
    switch (result) {
        case MotionResult::Succeeded:   return "Succeeded";
        case MotionResult::Cancelled:   return "Cancelled";
        case MotionResult::TimedOut:    return "TimedOut";
        case MotionResult::NoOdometry:  return "NoOdometry";
        case MotionResult::InvalidGoal: return "InvalidGoal";
    }
    return "Unknown";
}

/**
 * @brief Tuning and tolerance parameters for closed-loop motion commands.
 */
struct MotionParams {
    double linear_speed = 0.25;               /**< Maximum linear speed (m/s). */
    double angular_speed = 0.5;               /**< Maximum angular speed (rad/s). */
    double position_tolerance = 0.05;         /**< Goal arrival radius (meters). */
    double yaw_tolerance = 0.05;              /**< Goal heading tolerance (radians). */
    double timeout_sec = 30.0;                /**< Maximum duration in seconds (<= 0 disables timeout). */
    double control_rate_hz = 20.0;            /**< Closed-loop control loop frequency (Hz). */
    double min_ackermann_linear_speed = 0.20; /**< Minimum linear speed (m/s) when steering in Ackermann mode. */
    double kp_linear = 1.0;                   /**< Proportional gain for linear position error. */
    double kp_angular = 2.0;                  /**< Proportional gain for angular heading error. */
    double kp_z = 1.0;                        /**< Proportional gain for vertical Z error (Holonomic3D). */
    bool match_final_yaw = true;              /**< Whether to align with the goal pose's yaw after reaching position. */
};

/**
 * @brief Cartesian trajectory interpolation mode for the myCobot 280 M5 arm.
 */
enum class ArmMoveMode {
    Angular = 0, /**< Joint-space point-to-point interpolation (myCobot model=0). */
    Linear = 1   /**< Straight-line Cartesian end-effector interpolation (myCobot model=1). */
};

/**
 * @brief Convert an ArmMoveMode enum value to a human-readable string.
 * @param mode Cartesian arm move mode enum value.
 * @return Null-terminated string literal naming the move mode.
 */
inline const char* toString(ArmMoveMode mode) {
    switch (mode) {
        case ArmMoveMode::Angular: return "Angular";
        case ArmMoveMode::Linear:  return "Linear";
    }
    return "Unknown";
}

/**
 * @brief End-effector Cartesian pose in the myCobot 280 M5 base frame.
 *
 * Positions (x, y, z) are expressed in millimeters and orientations (rx, ry, rz)
 * are expressed in degrees using intrinsic ZYX Euler angles.
 */
struct ArmCoords {
    double x = 0.0;  /**< X coordinate in millimeters. */
    double y = 0.0;  /**< Y coordinate in millimeters. */
    double z = 0.0;  /**< Z coordinate in millimeters. */
    double rx = 0.0; /**< Roll angle around X in degrees (intrinsic ZYX Euler). */
    double ry = 0.0; /**< Pitch angle around Y in degrees (intrinsic ZYX Euler). */
    double rz = 0.0; /**< Yaw angle around Z in degrees (intrinsic ZYX Euler). */
};

/**
 * @brief Workspace safety bounds for myCobot 280 M5 Cartesian end-effector commands.
 *
 * Default bounds match the physical myCobot 280 M5 workspace envelope
 * (millimeters for x/y/z, degrees for rx/ry/rz). Bounds are evaluated safely
 * via std::min/std::max so reversed min/max pairs never cause undefined behavior.
 */
struct ArmCoordLimits {
    double x_min = -280.0;  /**< Minimum X coordinate in millimeters. */
    double x_max = 280.0;   /**< Maximum X coordinate in millimeters. */
    double y_min = -280.0;  /**< Minimum Y coordinate in millimeters. */
    double y_max = 280.0;   /**< Maximum Y coordinate in millimeters. */
    double z_min = -15.0;   /**< Minimum Z coordinate in millimeters (floor/chassis clearance). */
    double z_max = 412.0;   /**< Maximum Z coordinate in millimeters (pymycobot hard limit is 412.67). */
    double rx_min = -180.0; /**< Minimum roll angle rx in degrees. */
    double rx_max = 180.0;  /**< Maximum roll angle rx in degrees. */
    double ry_min = -180.0; /**< Minimum pitch angle ry in degrees. */
    double ry_max = 180.0;  /**< Maximum pitch angle ry in degrees. */
    double rz_min = -180.0; /**< Minimum yaw angle rz in degrees. */
    double rz_max = 180.0;  /**< Maximum yaw angle rz in degrees. */
    double shoulder_z_mm = 131.56; /**< Z height of Joint 2 shoulder in mm (myCobot 280 M5 d1). */
    double max_reach_mm = 300.0;   /**< Maximum spherical reach from shoulder in mm (<= 0 disables check). */

    /**
     * @brief Compute Euclidean distance from the Joint 2 shoulder (0, 0, shoulder_z_mm) in mm.
     * @param c Cartesian coordinates.
     * @return Distance from the shoulder center in millimeters.
     */
    double distanceFromShoulder(const ArmCoords& c) const {
        const double dz = c.z - shoulder_z_mm;
        return std::sqrt(c.x * c.x + c.y * c.y + dz * dz);
    }

    /**
     * @brief Clamp each coordinate of @p c into [min, max] bounds.
     * @param c Input Cartesian coordinates.
     * @return Clamped ArmCoords within workspace limits.
     */
    ArmCoords clamp(const ArmCoords& c) const {
        auto clamp_pair = [](double val, double a, double b) {
            return std::clamp(val, std::min(a, b), std::max(a, b));
        };
        return ArmCoords{
            clamp_pair(c.x, x_min, x_max),
            clamp_pair(c.y, y_min, y_max),
            clamp_pair(c.z, z_min, z_max),
            clamp_pair(c.rx, rx_min, rx_max),
            clamp_pair(c.ry, ry_min, ry_max),
            clamp_pair(c.rz, rz_min, rz_max)
        };
    }

    /**
     * @brief Check whether all 6 coordinates of @p c are finite and within bounds.
     * @param c Cartesian coordinates to validate.
     * @return True if every field is finite and inside its [min, max] interval.
     */
    bool isWithin(const ArmCoords& c) const {
        auto in_range = [](double val, double a, double b) {
            return std::isfinite(val) && val >= std::min(a, b) && val <= std::max(a, b);
        };
        return in_range(c.x, x_min, x_max) &&
               in_range(c.y, y_min, y_max) &&
               in_range(c.z, z_min, z_max) &&
               in_range(c.rx, rx_min, rx_max) &&
               in_range(c.ry, ry_min, ry_max) &&
               in_range(c.rz, rz_min, rz_max);
    }

    /**
     * @brief Check whether @p c is within both the Cartesian bounding box and spherical reach.
     * @param c Cartesian coordinates to validate.
     * @return True if inside box bounds and within max_reach_mm of the shoulder (when > 0).
     */
    bool isReachable(const ArmCoords& c) const {
        if (!isWithin(c)) {
            return false;
        }
        if (max_reach_mm > 0.0 && distanceFromShoulder(c) > max_reach_mm) {
            return false;
        }
        return true;
    }
};

} // namespace robot_sdk
