/**
 * @file ros2_native.hpp
 * @brief Optional escape hatch exposing the underlying rclcpp::Node of Ros2Transport.
 *
 * This header is strictly opt-in and is NEVER included by <robot_sdk/robot_sdk.hpp>.
 * External projects that already depend on ROS 2 can include this header to
 * create custom rclcpp publishers, subscribers, or service clients on the SDK's
 * existing node and executor.
 */

#pragma once

#include <rclcpp/node.hpp>
#include <robot_sdk/transport.hpp>

namespace robot_sdk {

/**
 * @brief Return the underlying rclcpp::Node owned by a Ros2Transport instance.
 *
 * Subscriptions or timers created on this node will automatically spin on
 * Ros2Transport's internal SingleThreadedExecutor.
 *
 * @param transport Active Ros2Transport instance.
 * @return Shared pointer to the underlying rclcpp::Node.
 */
rclcpp::Node::SharedPtr getRos2Node(Ros2Transport& transport);

} // namespace robot_sdk
