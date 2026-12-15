#pragma once
#include <array>
#include <string>
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "legged_ros2_control/joy_mapping.hpp"

namespace legged
{
class Teleop : public rclcpp::Node
{
public:
  Teleop();

private:
  using Switch = controller_manager_msgs::srv::SwitchController;
  using Joy = sensor_msgs::msg::Joy;
  void handle(const Joy & msg);
  void switch_controller(size_t slot);
  using Check = std_srvs::srv::Trigger;
  std::array<rclcpp::Client<Check>::SharedPtr, 10> checks_;
  uint64_t request_id_ = 0;
  std::array<std::string, 10> slots_;
  std::array<bool, joy::BUTTONS> pressed_{};
  double deadzone_, vx_, vy_, wz_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_;
  rclcpp::Subscription<Joy>::SharedPtr joy_;
  rclcpp::Client<Switch>::SharedPtr client_;
};
}
