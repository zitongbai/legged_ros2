#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include "legged_sim_hardware/sim_system_interface.hpp"

using namespace std::chrono_literals;

namespace
{
hardware_interface::HardwareInfo description(bool writable)
{
  hardware_interface::HardwareInfo info;
  info.hardware_parameters["enable_lowlevel_write"] = writable ? "true" : "false";
  info.hardware_parameters["sim_state_topic"] = "/test_sim/state";
  info.hardware_parameters["sim_cmd_topic"] = "/test_sim/cmd";
  for (const auto name : {"a", "b"}) {
    hardware_interface::ComponentInfo joint;
    joint.name = name;
    hardware_interface::InterfaceInfo effort;
    effort.name = "effort";
    effort.min = "-5";
    effort.max = "5";
    joint.command_interfaces.push_back(effort);
    info.joints.push_back(joint);
  }
  hardware_interface::ComponentInfo sensor;
  sensor.name = "base_imu";
  info.sensors.push_back(sensor);
  return info;
}

TEST(SimHardware, RejectDuplicateJoints)
{
  auto info = description(false);
  info.joints[1].name = "a";
  legged::SimSystemInterface hw;
  EXPECT_EQ(hw.on_init(info), legged::CallbackReturn::ERROR);
}

TEST(SimHardware, ReadOnlyDoesNotAdvertise)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("test_read_only");
  legged::SimSystemInterface hw;
  const auto ok = legged::CallbackReturn::SUCCESS;
  rclcpp_lifecycle::State life;
  ASSERT_EQ(hw.on_init(description(false)), ok);
  ASSERT_EQ(hw.on_configure(life), ok);
  ASSERT_EQ(hw.on_activate(life), ok);
  for (int i = 0; i < 100 && !node->count_subscribers("/test_sim/state"); ++i) {
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_GE(node->count_subscribers("/test_sim/state"), 1u);
  EXPECT_EQ(node->count_publishers("/test_sim/cmd"), 0u);
  EXPECT_EQ(hw.on_deactivate(life), ok);
  EXPECT_EQ(hw.on_cleanup(life), ok);
  rclcpp::shutdown();
}

TEST(SimHardware, MappingTimeoutAndSafeOutput)
{
  using State = legged_msgs::msg::SimLowState;
  using Cmd = legged_msgs::msg::SimLowCmd;
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("sim_test");
  auto pub = node->create_publisher<State>("/test_sim/state", 1);
  Cmd last;
  auto sub = node->create_subscription<Cmd>("/test_sim/cmd", 1, [&](const Cmd & c) {last = c;});
  legged::SimSystemInterface hw;
  const auto ok = legged::CallbackReturn::SUCCESS;
  rclcpp_lifecycle::State life;
  ASSERT_EQ(hw.on_init(description(true)), ok);
  auto state = hw.export_state_interfaces();
  auto command = hw.export_command_interfaces();
  ASSERT_EQ(hw.on_configure(life), ok);
  ASSERT_EQ(hw.on_activate(life), ok);
  const auto period = rclcpp::Duration::from_seconds(0.001);
  auto read = [&]() {hw.read(node->now(), period);};
  read();
  EXPECT_TRUE(std::isnan(state[0].get_value()));
  State s;
  s.joint_names = {"b", "a"};
  s.position = {1, 2};
  s.velocity = s.effort = {0, 0};
  s.imu_names = {"extra", "base_imu"};
  s.imus.resize(2);
  s.imus[0].orientation.w = s.imus[1].orientation.w = 1;
  s.imus[1].angular_velocity.y = 3;
  auto receive = [&](bool valid) {
      for (int i = 0; i < 300; ++i) {
        s.header.stamp = node->now();
        pub->publish(s);
        std::this_thread::sleep_for(5ms);
        read();
        if (std::isfinite(state[0].get_value()) == valid) {return true;}
      }
      return false;
    };
  ASSERT_TRUE(receive(true));
  EXPECT_EQ(state[0].get_value(), 2);
  EXPECT_EQ(state[15].get_value(), 3);
  command[2].set_value(8);
  command[3].set_value(10);
  for (int i = 0; i < 100 && last.kp.empty(); ++i) {
    hw.write(node->now(), period);
    std::this_thread::sleep_for(5ms);
    rclcpp::spin_some(node);
  }
  ASSERT_EQ(last.kp.size(), 2u);
  EXPECT_EQ(last.kp[0], 10);
  EXPECT_EQ(last.effort[0], 5);
  std::this_thread::sleep_for(130ms);
  read();
  EXPECT_TRUE(std::isnan(state[0].get_value()));
  ASSERT_TRUE(receive(true));
  s.imus[1].orientation.w = 0;
  ASSERT_TRUE(receive(false));
  s.imus[1].orientation.w = 1;
  ASSERT_TRUE(receive(true));
  s.velocity.clear();
  ASSERT_TRUE(receive(false));
  s.velocity = {0, 0};
  ASSERT_TRUE(receive(true));
  s.position[0] = std::numeric_limits<double>::infinity();
  ASSERT_TRUE(receive(false));
  s.position[0] = 1;
  ASSERT_TRUE(receive(true));
  std::swap(s.joint_names[0], s.joint_names[1]);
  ASSERT_TRUE(receive(false));
  ASSERT_EQ(hw.on_deactivate(life), ok);
  for (int i = 0; i < 100 && last.kp[0] != 0; ++i) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_EQ(last.kp[0], 0);
  EXPECT_EQ(last.effort[0], 0);
  ASSERT_EQ(hw.on_cleanup(life), ok);
  rclcpp::shutdown();
}
}  // namespace
