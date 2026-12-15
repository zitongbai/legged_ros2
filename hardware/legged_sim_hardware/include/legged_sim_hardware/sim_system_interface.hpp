#pragma once

#include <atomic>
#include <thread>
#include <string>
#include <vector>
#include <memory>
#include "legged_msgs/msg/sim_low_cmd.hpp"
#include "legged_msgs/msg/sim_low_state.hpp"
#include "legged_ros2_control/legged_system_interface.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"

namespace legged
{
class SimSystemInterface : public LeggedSystemInterface
{
  using Lifecycle = rclcpp_lifecycle::State;
  using State = legged_msgs::msg::SimLowState;
  using Command = legged_msgs::msg::SimLowCmd;
  using Publisher = realtime_tools::RealtimePublisher<Command>;

public:
  ~SimSystemInterface() override;
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  CallbackReturn on_configure(const Lifecycle &) override;
  CallbackReturn on_cleanup(const Lifecycle &) override;
  CallbackReturn on_activate(const Lifecycle &) override;
  CallbackReturn on_deactivate(const Lifecycle &) override;
  return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  struct Sample
  {
    State data{};
    int64_t stamp{0};
  };
  bool build_joint_data_() override;
  void stop();
  bool accept(const State & state);
  bool fresh(int64_t now) const;
  void fill_command(Command & cmd, const rclcpp::Time & stamp);

  std::string state_topic_, cmd_topic_;
  bool sim_time_{false}, active_{false}, healthy_{false}, mapping_fault_{false};
  int64_t stamp_{0};
  std::vector<std::string> joints_, imus_;
  std::vector<size_t> joint_indices_, imu_indices_;
  realtime_tools::RealtimeBuffer<Sample> buffer_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<State>::SharedPtr sub_;
  rclcpp::Publisher<Command>::SharedPtr pub_;
  std::unique_ptr<Publisher> realtime_pub_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::atomic<bool> running_{false};
  std::thread thread_;
  Command zero_;
};
}  // namespace legged
