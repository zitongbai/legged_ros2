#pragma once
#include <realtime_tools/realtime_publisher.hpp>
#include "legged_msgs/msg/rl_diagnostics.hpp"
#include "legged_ros2_controller/legged_ros2_controller.hpp"
#include "legged_rl_controller/ros/input_subscribers.hpp"
#include "legged_rl_controller/core/policy.hpp"

namespace legged
{
class LeggedRLController : public LeggedController
{
public:
  using State = rclcpp_lifecycle::State;
  CallbackReturn on_init() override;
  CallbackReturn on_configure(const State & previous) override;
  CallbackReturn on_activate(const State & previous) override;
  CallbackReturn on_deactivate(const State & previous) override;
  CallbackReturn on_cleanup(const State & previous) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using Diagnostics = legged_msgs::msg::RLDiagnostics;
  void read_robot_state();
  bool write_joint_command(const core::PolicyOutput & out);
  void publish_diagnostics(
    const rclcpp::Time & time, const rclcpp::Duration & period,
    float step_ms, const core::ExternalInput & ext, const core::PolicyOutput & out);
  std::unique_ptr<core::Policy> policy_;
  core::RobotState state_;
  std::vector<float> zeros_;
  float safe_kd_ = 1;
  int64_t activation_ns_ = 0;
  std::unique_ptr<InputSubscribers> inputs_;
  rclcpp_lifecycle::LifecyclePublisher<Diagnostics>::SharedPtr publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Diagnostics>> diagnostics_;
};
}
