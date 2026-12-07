/**
 * @file robot_sdk.hpp
 * @brief Convenience umbrella header for the pure C++17 robot_sdk API.
 *
 * External applications should include this single header. It intentionally
 * omits ros2_native.hpp so consumer code never pulls in rclcpp or ROS 2
 * message headers.
 */

#pragma once

#include <robot_sdk/types.hpp>
#include <robot_sdk/transport.hpp>
#include <robot_sdk/modules.hpp>
#include <robot_sdk/robot.hpp>
#include <robot_sdk/robot_factory.hpp>
#include <robot_sdk/motion_controller.hpp>
