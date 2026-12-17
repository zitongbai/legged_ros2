#pragma once
#include <memory>
#include <std_msgs/msg/header.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <vector>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include "legged_rl_controller/core/policy_spec.hpp"
#include "legged_rl_controller/core/types.hpp"

namespace legged
{
class InputSubscribers
{
public:
  InputSubscribers(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
    const core::PolicySpec & spec);
  void activate(int64_t activation_ns);
  void deactivate();
  // The scan view remains valid until the next collect() on the control thread.
  core::ExternalInput collect(int64_t activation_ns);

private:
  struct Stamp
  {
    int64_t ns = -1;
    bool valid = false;
    double age(int64_t now) const {return ns < 0 ? -1.0 : (now - ns) * 1e-9;}
  };
  struct Motion : Stamp
  {
    Eigen::Vector3f velocity{Eigen::Vector3f::Zero()};
    Eigen::Vector3f position{Eigen::Vector3f::Zero()};
    Eigen::Quaternionf rotation{Eigen::Quaternionf::Identity()};
    std::string frame;
  };
  struct Scan : Stamp
  {
    std::vector<float> data;
  };
  template<class T>
  using Buffer = realtime_tools::RealtimeBuffer<T>;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr check_service_;
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<Buffer<Motion>> velocity_, odom_, anchor_;
  std::shared_ptr<Buffer<Scan>> scan_;
  std::shared_ptr<Buffer<Motion>> goal_;
  std::shared_ptr<Buffer<int64_t>> reset_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Header>::SharedPtr goal_session_;
  std::string goal_frame_;
  double timeout_ = 0;
  int64_t hold_since_ = -1;
  Eigen::Vector3f hold_position_{Eigen::Vector3f::Zero()};
  Eigen::Quaternionf hold_rotation_{Eigen::Quaternionf::Identity()};
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
};
}
