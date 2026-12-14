#pragma once
#include <cstring>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "legged_ros2_control/joy_mapping.hpp"
#include "legged_unitree_hardware/unitree_joystick.hpp"

namespace legged
{
template<class Message, class Decode>
int run_bridge(int argc, char ** argv, const char * name, const char * topic, Decode decode)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(name);
  auto pub = node->create_publisher<sensor_msgs::msg::Joy>("/joy", 1);
  auto sub = node->create_subscription<Message>(
    topic, rclcpp::SensorDataQoS(),
    [&](const Message & msg) {
      const auto data = decode(msg);
      const auto & b = data.btn.components;
      sensor_msgs::msg::Joy out;
      out.header.stamp = node->now();
      static_assert(
        joy::AXES == 4 && joy::BUTTONS == 14);
      out.axes = {data.lx, data.ly, data.rx, data.ry};
      out.buttons = {b.A, b.B, b.X, b.Y, b.L1, b.R1, b.L2, b.R2, b.Select, b.Start, b.up, b.down, b.left, b.right};
      pub->publish(out);
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
}
