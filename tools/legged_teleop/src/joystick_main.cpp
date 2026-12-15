#include "legged_teleop/joystick_teleop_node.hpp"
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<legged::Teleop>());
  rclcpp::shutdown();
}
