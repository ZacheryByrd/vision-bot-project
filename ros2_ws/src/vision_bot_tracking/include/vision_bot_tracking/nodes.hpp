// The tracking nodes, for their executables' main functions. Containers load
// them as the components vision_bot_tracking::DroneDetector and
// vision_bot_tracking::DroneTracker.
#pragma once

#include <rclcpp/rclcpp.hpp>

namespace vision_bot_tracking
{

// Each throws std::invalid_argument when its parameters are not usable.
rclcpp::Node::SharedPtr make_drone_detector(const rclcpp::NodeOptions & options);
rclcpp::Node::SharedPtr make_drone_tracker(const rclcpp::NodeOptions & options);

}  // namespace vision_bot_tracking
