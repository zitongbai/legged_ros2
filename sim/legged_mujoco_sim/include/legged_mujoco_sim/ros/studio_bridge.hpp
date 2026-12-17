#pragma once

#include "legged_msgs/msg/studio_input.hpp"
#include "legged_msgs/msg/studio_status.hpp"
#include "legged_mujoco_sim/studio/studio.hpp"
#include "rclcpp/rclcpp.hpp"

namespace legged::sim
{
class StudioBridge
{
public:
  StudioBridge(const rclcpp::Node::SharedPtr & node, Studio & studio);
  void publish(const rclcpp::Time & stamp);

private:
  using Status = legged_msgs::msg::StudioStatus;
  using Input = legged_msgs::msg::StudioInput;
  Studio & studio_;
  rclcpp::Publisher<Input>::SharedPtr publisher_;
  rclcpp::Subscription<Status>::SharedPtr subscription_;
  std::chrono::steady_clock::time_point received_{}, next_{};
  uint8_t directions_{};
};
}  // namespace legged::sim
