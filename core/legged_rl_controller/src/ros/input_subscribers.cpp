#include "legged_rl_controller/ros/input_subscribers.hpp"
#include <algorithm>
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
  if (spec.need_goal) {
    using Empty = std_msgs::msg::Empty;
    const auto source = topic("goal_source");
    goal_frame_ = topic("goal_frame");
    const bool stream = source == "cmd_vel";
    timeout_ = stream ? node->get_parameter("goal_timeout_s").as_double() : 0;
    if ((!stream && source != "pose") || goal_frame_.empty() ||
      (stream && (!std::isfinite(timeout_) || timeout_ <= 0)))
    {
      throw std::invalid_argument("Invalid goal source, frame or timeout");
    }
    goal_ = std::make_shared<Buffer<Motion>>();
    subscriptions_.push_back(
      node->create_subscription<Anchor>(
        topic(stream ? "teleop_goal_topic" : "goal_pose_topic"),
        stream ? qos : rclcpp::QoS(1),
        [buf = goal_, frame = goal_frame_](const Anchor & msg) {
          Motion sample;
          sample.ns = stamp(msg.header.stamp);
          sample.valid = sample.ns > 0 && msg.header.frame_id == frame &&
          pose(msg.pose, sample.position, sample.rotation);
          buf->writeFromNonRT(sample);
        }));
    reset_ = std::make_shared<Buffer<int64_t>>(0);
    cancel_ = std::make_shared<Buffer<int64_t>>(0);
    auto listen = [&](const char * key, const auto & buffer) {
        subscriptions_.push_back(
          node->create_subscription<Empty>(
            key, 1, [buffer, clock = clock_](const Empty &) {
              buffer->writeFromNonRT(clock->now().nanoseconds());
            }));
      };
    listen("robot_odom_bridge/odom_reset", reset_);
    if (stream) {
      reset_teleop_ = node->create_publisher<Empty>("teleop/reset_goal", 1);
    } else {
      listen("~/cancel_goal", cancel_);
    }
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
  if (scan_ || anchor_ || odom_) {
    // Same mutually exclusive callback group as the subscriptions. Never call collect()
    // here: swapping RT buffers would invalidate the scan used by the control loop.
    using Check = std_srvs::srv::Trigger;
    check_service_ = node->create_service<Check>(
      "~/check_perception",
      [clock = clock_, scan = scan_, anchor = anchor_, odom = odom_,
      reset = reset_, frame = goal_frame_,
      scan_ttl = spec.scan.timeout, anchor_ttl = spec.anchor_timeout, odom_ttl = spec.odom_timeout]
        (Check::Request::SharedPtr, Check::Response::SharedPtr reply) {
        const auto now = clock->now().nanoseconds();
        const auto since = reset ? *reset->readFromNonRT() : 0;
        auto fresh = [now, since](const Stamp & sample, double ttl) {
          return sample.valid && sample.ns > since && sample.ns <= now && sample.age(now) <= ttl;
        };
        const auto * a = anchor ? anchor->readFromNonRT() : nullptr;
        const auto * o = odom ? odom->readFromNonRT() : nullptr;
        const auto * s = scan ? scan->readFromNonRT() : nullptr;
        if (a && (!fresh(*a, anchor_ttl) || (!frame.empty() && a->frame != frame))) {
          reply->message = "invalid_anchor";
        } else if (o && (!fresh(*o, odom_ttl) || !o->velocity.allFinite() ||
        (a && o->frame != a->frame)))
        {
          reply->message = "invalid_odom";
        } else if (s && (!fresh(*s, scan_ttl) ||
        !std::all_of(s->data.begin(), s->data.end(), [](float x) {return std::isfinite(x);})))
        {
          reply->message = "invalid_scan";
        } else {
          reply->success = true;
        }
      });
  }
}

void InputSubscribers::activate()
{
  hold_since_ = -1;
  if (reset_teleop_) {
    reset_teleop_->on_activate();
    reset_teleop_->publish(std_msgs::msg::Empty{});
  }
}

core::ExternalInput InputSubscribers::collect(int64_t activation_ns)
{
  core::ExternalInput e;
  const auto * velocity = velocity_ ? velocity_->readFromRT() : nullptr;
  const auto * scan = scan_ ? scan_->readFromRT() : nullptr;
  const auto * odom = odom_ ? odom_->readFromRT() : nullptr;
  const auto * anchor = anchor_ ? anchor_->readFromRT() : nullptr;
  const auto * goal = goal_ ? goal_->readFromRT() : nullptr;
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
  if (goal && anchor) {
    // A new odom origin invalidates both the target and the policy history.
    if (*reset_->readFromRT() > activation_ns || anchor->frame != goal_frame_) {
      e.has_anchor_pose = false;
      return e;
    }
    const auto since = std::max(activation_ns, *cancel_->readFromRT());
    if (goal->ns > since) {
      e.has_goal = goal->valid && goal->ns <= now_ns &&
        (!reset_teleop_ || goal->age(now_ns) <= timeout_);
      e.goal_pos_w = goal->position;
      e.goal_quat_w = goal->rotation;
    } else if (e.has_anchor_pose) {
      if (hold_since_ != since) {
        hold_since_ = since;
        hold_position_ = e.anchor_pos_w;
        hold_rotation_ = e.anchor_quat_w;
      }
      e.has_goal = true;
      e.goal_pos_w = hold_position_;
      e.goal_quat_w = hold_rotation_;
    }
  }
  return e;
}
}
