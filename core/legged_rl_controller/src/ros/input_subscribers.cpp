#include "legged_rl_controller/ros/input_subscribers.hpp"
#include <cmath>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include "legged_msgs/msg/height_scan.hpp"
#include "legged_rl_controller/core/math_utils.hpp"

namespace legged
{
namespace
{
int64_t stamp(const builtin_interfaces::msg::Time & time)
{
  return time.sec < 0 || time.nanosec >= 1000000000u ? -1 :
         int64_t(time.sec) * 1000000000 + time.nanosec;
}
bool pose(const geometry_msgs::msg::Pose & msg, core::Vec3 & p, core::Quat & q)
{
  const auto & v = msg.position;
  p = core::Vec3(v.x, v.y, v.z);
  const auto & r = msg.orientation;
  return p.allFinite() && core::quat_from_xyzw({r.x, r.y, r.z, r.w}, q);
}
}
InputSubscribers::InputSubscribers(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const core::PolicySpec & spec)
{
  clock_ = node->get_clock();
  using Twist = geometry_msgs::msg::Twist;
  using Height = legged_msgs::msg::HeightScan;
  using Odom = nav_msgs::msg::Odometry;
  using Anchor = geometry_msgs::msg::PoseStamped;
  auto topic = [&](const char * key) {return node->get_parameter(key).as_string();};
  auto qos = rclcpp::SensorDataQoS().keep_last(1);
  if (spec.need_velocity) {
    velocity_ = std::make_shared<Buffer<Motion>>();
    subscriptions_.push_back(
      node->create_subscription<Twist>(
        topic("cmd_vel_topic"), qos,
        [buf = velocity_, clock = node->get_clock()](const Twist & msg) {
          Motion sample;
          sample.ns = clock->now().nanoseconds();
          sample.velocity = core::Vec3(msg.linear.x, msg.linear.y, msg.angular.z);
          sample.valid = true;
          buf->writeFromNonRT(sample);
        }));
  }
  if (spec.scan.nx) {
    scan_ = std::make_shared<Buffer<Scan>>();
    subscriptions_.push_back(
      node->create_subscription<Height>(
        topic("height_scan_topic"), qos,
        [buf = scan_, grid = spec.scan](const Height & msg) {
          Scan sample;
          sample.ns = stamp(msg.measurement_stamp);
          sample.valid = sample.ns > 0 && stamp(msg.header.stamp) >= sample.ns &&
          msg.header.frame_id == grid.frame &&
          std::abs(msg.offset_x - grid.center[0]) < 1e-4f &&
          std::abs(msg.offset_y - grid.center[1]) < 1e-4f &&
          msg.size_x == grid.nx && msg.size_y == grid.ny && msg.ordering == "xy" &&
          std::abs(msg.resolution - grid.resolution) < 1e-4f &&
          msg.data.size() == grid.nx * grid.ny;
          if (sample.valid) {
            sample.data = msg.data;
          }
          buf->writeFromNonRT(sample);
        }));
  }
  if (spec.need_odom) {
    odom_ = std::make_shared<Buffer<Motion>>();
    subscriptions_.push_back(
      node->create_subscription<Odom>(
        topic("odom_topic"), qos,
        [buf = odom_, root = spec.root](const Odom & msg) {
          Motion sample;
          sample.ns = stamp(msg.header.stamp);
          sample.frame = msg.header.frame_id;
          const auto & v = msg.twist.twist.linear;
          sample.velocity = core::Vec3(v.x, v.y, v.z);
          sample.valid = !sample.frame.empty() && msg.child_frame_id == root &&
          pose(msg.pose.pose, sample.position, sample.rotation);
          buf->writeFromNonRT(sample);
        }));
  }
  if (spec.need_anchor) {
    anchor_ = std::make_shared<Buffer<Motion>>();
    subscriptions_.push_back(
      node->create_subscription<Anchor>(
        topic("anchor_pose_topic"), qos,
        [buf = anchor_](const Anchor & msg) {
          Motion sample;
          sample.ns = stamp(msg.header.stamp);
          sample.frame = msg.header.frame_id;
          sample.valid = !sample.frame.empty() && pose(msg.pose, sample.position, sample.rotation);
          buf->writeFromNonRT(sample);
        }));
  }
}

core::ExternalInput InputSubscribers::collect(int64_t activation_ns)
{
  core::ExternalInput e;
  const auto * velocity = velocity_ ? velocity_->readFromRT() : nullptr;
  const auto * scan = scan_ ? scan_->readFromRT() : nullptr;
  const auto * odom = odom_ ? odom_->readFromRT() : nullptr;
  const auto * anchor = anchor_ ? anchor_->readFromRT() : nullptr;
  // Stamp the snapshot after reading. A callback may post after the cycle began.
  const int64_t now_ns = clock_->now().nanoseconds();
  if (velocity) {
    const auto & v = *velocity;
    e.has_velocity_cmd = v.valid && v.ns >= activation_ns;
    e.velocity_cmd_age_s = e.has_velocity_cmd ? v.age(now_ns) : -1;
    e.velocity_cmd = v.velocity;
  }
  if (scan) {
    const auto & s = *scan;
    e.has_height_scan = s.valid;
    e.height_scan_age_s = s.age(now_ns);
    e.height_scan_seq = s.ns;
    e.height_scan_size = s.data.size();
    e.height_scan_data = s.data.data();
  }
  if (odom) {
    e.has_odom = odom->valid;
    e.odom_age_s = odom->age(now_ns);
    e.root_pos_w = odom->position;
    e.root_quat_w = odom->rotation;
    e.root_lin_vel_b = odom->velocity;
  }
  if (anchor) {
    const auto & a = *anchor;
    e.has_anchor_pose = a.valid && (!odom || odom->frame == a.frame);
    e.anchor_pose_age_s = a.age(now_ns);
    e.anchor_pos_w = a.position;
    e.anchor_quat_w = a.rotation;
  }
  return e;
}
}
