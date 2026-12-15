#include <gtest/gtest.h>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include "legged_msgs/msg/height_scan.hpp"
#include "legged_rl_controller/ros/input_subscribers.hpp"

namespace legged
{
TEST(Subscriber, ValidateFramesAndRefresh) {
  using Height = legged_msgs::msg::HeightScan;
  using Odom = nav_msgs::msg::Odometry;
  using Pose = geometry_msgs::msg::PoseStamped;
  using Twist = geometry_msgs::msg::Twist;
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("subscriber_test");
  node->declare_parameter("cmd_vel_topic", "~/velocity");
  node->declare_parameter("odom_topic", "~/odom");
  node->declare_parameter("anchor_pose_topic", "~/pose");
  node->declare_parameter("height_scan_topic", "~/scan");
  core::PolicySpec spec;
  spec.need_velocity = spec.need_odom = spec.need_anchor = true;
  spec.root = "pelvis";
  spec.scan.frame = "torso_link";
  spec.scan.timeout = 0.25;
  spec.scan.resolution = 0.1f;
  spec.scan.nx = 2;
  spec.scan.ny = 1;
  InputSubscribers inputs(node, spec);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  auto velocity = node->create_publisher<Twist>("~/velocity", 1);
  auto odom = node->create_publisher<Odom>("~/odom", 1);
  auto pose_pub = node->create_publisher<Pose>("~/pose", 1);
  auto scan = node->create_publisher<Height>("~/scan", 1);
  velocity->on_activate();
  odom->on_activate();
  pose_pub->on_activate();
  scan->on_activate();

  using Check = std_srvs::srv::Trigger;
  auto client = node->create_client<Check>("~/check_perception");
  ASSERT_TRUE(client->wait_for_service(std::chrono::seconds(2)));
  auto ready = [&]() {
      auto future = client->async_send_request(std::make_shared<Check::Request>());
      if (executor.spin_until_future_complete(future, std::chrono::seconds(1)) !=
        rclcpp::FutureReturnCode::SUCCESS) {throw std::runtime_error("Check timed out");}
      return future.get()->success;
    };
  EXPECT_FALSE(ready());
  EXPECT_EQ(inputs.collect(0).height_scan_age_s, -1);
  Height grid;
  grid.header.frame_id = "torso_link";
  grid.size_x = 2;
  grid.size_y = 1;
  grid.resolution = 0.1;
  grid.ordering = "xy";
  grid.data = {1.f, 2.f};
  Odom root;
  root.child_frame_id = "pelvis";
  root.header.frame_id = "world";
  root.pose.pose.orientation.w = 1;
  root.twist.twist.linear.x = 2;
  Pose anchor;
  anchor.header.frame_id = "world";
  anchor.pose.orientation.w = 1;
  Twist cmd;
  cmd.linear.x = 0.5;
  bool refresh = true;
  auto send = [&]() {
      grid.header.stamp = root.header.stamp = anchor.header.stamp = node->now();
      if (refresh) {grid.measurement_stamp = grid.header.stamp;}
      scan->publish(grid);
      odom->publish(root);
      pose_pub->publish(anchor);
      velocity->publish(cmd);
      for (int i = 0; i < 4; ++i) {
        executor.spin_once(std::chrono::milliseconds(10));
      }
      return inputs.collect(0);
    };
  core::ExternalInput e;
  for (int i = 0; i < 50; ++i) {
    e = send();
    if (e.has_height_scan && e.has_anchor_pose && e.has_odom && e.has_velocity_cmd) {break;}
  }
  ASSERT_TRUE(e.has_height_scan && e.has_anchor_pose && e.has_odom && e.has_velocity_cmd);
  EXPECT_TRUE(ready());
  EXPECT_FLOAT_EQ(e.height_scan_data[1], 2);
  EXPECT_FLOAT_EQ(e.root_lin_vel_b.x(), 2);
  EXPECT_FLOAT_EQ(e.velocity_cmd.x(), 0.5);
  EXPECT_EQ(inputs.collect(0).height_scan_seq, e.height_scan_seq);
  EXPECT_FALSE(inputs.collect(node->now().nanoseconds() + 1).has_velocity_cmd);
  refresh = false;
  EXPECT_EQ(send().height_scan_seq, e.height_scan_seq);
  grid.measurement_stamp = node->now() - rclcpp::Duration::from_seconds(1);
  EXPECT_GE(send().height_scan_age_s, 1);
  EXPECT_FALSE(ready());
  refresh = true;
  grid.data[0] = std::numeric_limits<float>::quiet_NaN();
  send();
  EXPECT_FALSE(ready());
  grid.data[0] = 1;
  grid.offset_x = 1;
  EXPECT_FALSE(send().has_height_scan);
  EXPECT_FALSE(ready());
  grid.offset_x = 0;
  grid.offset_y = 1;
  EXPECT_FALSE(send().has_height_scan);
  grid.offset_y = 0;
  grid.ordering = "yx";
  anchor.header.frame_id = "map";
  root.child_frame_id = "wrong";
  for (int i = 0; i < 50; ++i) {
    e = send();
    if (!e.has_height_scan && !e.has_odom && !e.has_anchor_pose) {break;}
  }
  EXPECT_FALSE(e.has_height_scan || e.has_odom || e.has_anchor_pose);
  rclcpp::shutdown();
}
}

namespace legged
{
TEST(Subscriber, GoalLifecycle) {
  using Pose = geometry_msgs::msg::PoseStamped;
  using Empty = std_msgs::msg::Empty;
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("goal_test");
  node->declare_parameter("anchor_pose_topic", "~/anchor");
  node->declare_parameter("goal_frame", "odom");
  node->declare_parameter("goal_source", "pose");
  node->declare_parameter("goal_pose_topic", "~/fixed");
  node->declare_parameter("teleop_goal_topic", "~/stream");
  node->declare_parameter("goal_timeout_s", 0.5);
  core::PolicySpec spec;
  spec.need_anchor = spec.need_goal = true;
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  auto anchor = node->create_publisher<Pose>("~/anchor", 1);
  auto fixed = node->create_publisher<Pose>("~/fixed", 1);
  auto stream = node->create_publisher<Pose>("~/stream", 1);
  auto cancel = node->create_publisher<Empty>("~/cancel_goal", 1);
  auto reset = node->create_publisher<Empty>("robot_odom_bridge/odom_reset", 1);
  anchor->on_activate();
  fixed->on_activate();
  stream->on_activate();
  cancel->on_activate();
  reset->on_activate();
  InputSubscribers inputs(node, spec);
  node->set_parameter(rclcpp::Parameter("goal_source", "cmd_vel"));
  InputSubscribers remote(node, spec);
  auto send = [&](auto & pub, const auto & msg) {
      for (int i = 0; i < 50 && !pub->get_subscription_count(); ++i) {
        executor.spin_once(std::chrono::milliseconds(5));
      }
      pub->publish(msg);
      executor.spin_once(std::chrono::milliseconds(100));
      executor.spin_all(std::chrono::milliseconds(10));
    };
  Pose msg;
  msg.header.frame_id = "odom";
  msg.header.stamp = node->now();
  msg.pose.orientation.w = 1;
  msg.pose.position.x = 3;
  send(anchor, msg);
  EXPECT_FLOAT_EQ(inputs.collect(0).goal_pos_w.x(), 3);
  msg.pose.position.x = 4;
  send(anchor, msg);
  EXPECT_FLOAT_EQ(inputs.collect(0).goal_pos_w.x(), 3);
  msg.pose.position.x = 7;
  msg.header.stamp = node->now() - rclcpp::Duration::from_seconds(1);
  send(fixed, msg);
  EXPECT_TRUE(inputs.collect(0).has_goal);
  EXPECT_FLOAT_EQ(inputs.collect(0).goal_pos_w.x(), 7);
  send(stream, msg);
  EXPECT_FALSE(remote.collect(0).has_goal);
  msg.header.stamp = node->now();
  send(stream, msg);
  EXPECT_TRUE(remote.collect(0).has_goal);
  EXPECT_FLOAT_EQ(remote.collect(node->now().nanoseconds()).goal_pos_w.x(), 4);
  send(cancel, Empty{});
  EXPECT_FLOAT_EQ(inputs.collect(0).goal_pos_w.x(), 4);
  msg.header.frame_id = "map";
  msg.header.stamp = node->now();
  send(fixed, msg);
  EXPECT_FALSE(inputs.collect(0).has_goal);
  send(reset, Empty{});
  EXPECT_FALSE(inputs.collect(0).has_anchor_pose);
  rclcpp::shutdown();
}
}
