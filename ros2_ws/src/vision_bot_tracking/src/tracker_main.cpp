// The standalone drone_tracker executable: a node that cannot start (a
// missing or bad parameter) logs why and exits with status 1, as the C++
// perception and control nodes do.
#include <exception>

#include <rclcpp/rclcpp.hpp>

#include "vision_bot_tracking/nodes.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::Node::SharedPtr node;
  try {
    node = vision_bot_tracking::make_drone_tracker(rclcpp::NodeOptions());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("drone_tracker"), "not starting: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
