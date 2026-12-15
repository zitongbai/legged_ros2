#include <algorithm>
#include "legged_mujoco_sim/ros/sim_node.hpp"

int main(int argc, char ** argv)
{
  using namespace legged::sim;
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("legged_mujoco_sim");
  try {
    run(node, std::find(args.begin(), args.end(), "--headless") != args.end());
    if (rclcpp::ok()) {rclcpp::shutdown();}
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "%s", e.what());
    if (rclcpp::ok()) {rclcpp::shutdown();}
    return 1;
  }
  return 0;
}
