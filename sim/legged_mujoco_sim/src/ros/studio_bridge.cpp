#include "legged_mujoco_sim/ros/studio_bridge.hpp"

#include <cstdio>

namespace legged::sim
{
using Wall = std::chrono::steady_clock;
StudioBridge::StudioBridge(const rclcpp::Node::SharedPtr & node, Studio & studio)
: studio_(studio)
{
  studio_.reply.teleop = true;
  publisher_ = node->create_publisher<Input>("sim/control/input", 10);
  subscription_ = node->create_subscription<Status>(
    "sim/control/status", 1, [this](const Status & msg) {
      const auto n = msg.names.size();
      if (n > wire::kMaxControllers || msg.states.size() != n ||
      msg.bindings.size() != n) {return;}
      auto & status = studio_.reply.status;
      status.count = static_cast<int>(n);
      for (size_t i = 0; i < n; ++i) {
        auto & c = status.controllers[i];
        c.binding = msg.bindings[i].empty() ? 0 : msg.bindings[i][0];
        std::snprintf(c.name, sizeof(c.name), "%s", msg.names[i].c_str());
        std::snprintf(c.state, sizeof(c.state), "%s", msg.states[i].c_str());
      }
      std::snprintf(status.message, sizeof(status.message), "%s", msg.message.c_str());
      std::snprintf(status.mode, sizeof(status.mode), "%s", msg.mode.c_str());
      status.pose = {msg.x, msg.y, msg.yaw};
      status.linear = msg.linear_gear;
      status.angular = msg.angular_gear;
      status.gears = msg.max_gear;
      status.speed = msg.linear_speed;
      status.turn = msg.angular_speed;
      status.released = msg.released_id;
      received_ = Wall::now();
    });
}

void StudioBridge::publish(const rclcpp::Time & stamp)
{
  const auto now = Wall::now();
  if (now - received_ > std::chrono::milliseconds(500) && studio_.reply.status.count) {
    studio_.reply.status = {};
  }
  if (!studio_.new_frame) {return;}
  const auto & frame = studio_.input;
  if (now < next_ && directions_ == frame.directions && !frame.stop && !frame.goal &&
    !frame.binding && !frame.linear && !frame.angular && !frame.prepare && !frame.reset &&
    !frame.place) {return;}
  next_ = now + std::chrono::milliseconds(30);
  directions_ = frame.directions;
  Input msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = "world";
  for (size_t i = 0; wire::kDirections[i]; ++i) {
    if (directions_ & (1 << i)) {msg.directions += wire::kDirections[i];}
  }
  if (frame.binding) {msg.binding = frame.binding;}
  msg.stop = frame.stop;
  msg.linear_gear = frame.linear;
  msg.angular_gear = frame.angular;
  msg.goal = frame.goal;
  msg.x = frame.pose.x;
  msg.y = frame.pose.y;
  msg.yaw = frame.pose.yaw;
  msg.release_id = studio_.release_id;
  publisher_->publish(msg);
}
}  // namespace legged::sim
