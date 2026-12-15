#pragma once
#include "std_srvs/srv/trigger.hpp"
#include <memory>
#include "legged_mujoco_sim/core/physics_engine.hpp"
#include "legged_mujoco_sim/sensors/height_scanner.hpp"
#include "legged_mujoco_sim/ros/conversions.hpp"
#include "legged_msgs/msg/height_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "rclcpp/rclcpp.hpp"

namespace legged::sim
{
class Perception
{
public:
  Perception(
    const rclcpp::Node::SharedPtr & node, const SimConfig & cfg,
    const PhysicsEngine & physics, const std::string & file);
  bool due(int64_t tick) const;
  bool has_height_scan() const {return scanner_ != nullptr;}
  void publish(
    int64_t tick, const rclcpp::Time & stamp, const PhysicsEngine & physics, const State & state,
    std::vector<Vector3> * hits);

private:
  using Height = legged_msgs::msg::HeightScan;
  using Odom = nav_msgs::msg::Odometry;
  using Reset = std_srvs::srv::Trigger;
  std::unique_ptr<Lidar> lidar_;
  int slice_every_{0};
  uint64_t generation_{0};
  rclcpp::Publisher<Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<Points>::SharedPtr points_pub_;
  rclcpp::Client<Reset>::SharedPtr reset_;
  Imu imu_;
  Cloud frame_;
  bool pending_{false};
  Points points_;
  int scan_every_{0}, pose_every_{0};
  std::unique_ptr<HeightScanner> scanner_;
  rclcpp::Publisher<Height>::SharedPtr heights_;
  rclcpp::Publisher<Odom>::SharedPtr odom_;
  rclcpp::Publisher<Pose>::SharedPtr anchor_, propagated_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  Height scan_;
  Pose pose_;
  Odom motion_;
};
}  // namespace legged::sim
