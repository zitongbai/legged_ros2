#include <gtest/gtest.h>
#include "legged_mujoco_sim/ros/conversions.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

namespace legged::sim
{
TEST(Conversions, LowLevelTimeAndQuaternion)
{
  LowCmd input;
  input.header.stamp.sec = 10;
  input.header.stamp.nanosec = 99;
  Command cmd;
  convert(input, cmd);
  EXPECT_EQ(cmd.stamp_ns, 10000000099LL);
  input.header.stamp.nanosec = 1000000000;
  convert(input, cmd);
  EXPECT_EQ(cmd.stamp_ns, 0);

  SimConfig cfg;
  cfg.joints = {"knee"};
  cfg.imus = {{"imu", "imu_frame", "attitude", "gyro", "acc"}};
  State sample;
  sample.imus.resize(1);
  sample.imus.front().orientation = {0.5, 0.5, -0.5, -0.5};
  LowState msg;
  msg.header.stamp.sec = 42;
  convert(sample, cfg, msg);
  ASSERT_EQ(msg.imus.size(), 1u);
  EXPECT_EQ(msg.imus.front().header.frame_id, "imu_frame");
  EXPECT_EQ(msg.imus.front().header.stamp.sec, 42);
  EXPECT_DOUBLE_EQ(msg.imus.front().orientation.w, 0.5);
  EXPECT_DOUBLE_EQ(msg.imus.front().orientation.y, -0.5);
}

TEST(Conversions, CloudUsesRelativeNanosecondsAndUint16Rings)
{
  Cloud frame{2000000000, {{1.f, 2.f, 3.f, 0, 0}, {-1.f, 0.f, 0.f, 3, 95000000}}};
  Points msg;
  convert(frame, msg);
  EXPECT_EQ(msg.header.stamp.sec, 2);
  ASSERT_EQ(msg.width, 2u);
  EXPECT_EQ(msg.row_step, msg.data.size());
  sensor_msgs::PointCloud2ConstIterator<float> x(msg, "x"), time(msg, "time");
  sensor_msgs::PointCloud2ConstIterator<uint16_t> ring(msg, "ring");
  EXPECT_FLOAT_EQ(*x, 1);
  EXPECT_EQ(*ring, 0);
  EXPECT_FLOAT_EQ(*time, 0);
  EXPECT_FLOAT_EQ(*(++x), -1);
  EXPECT_EQ(*(++ring), 3);
  EXPECT_FLOAT_EQ(*(++time), 95000000);
  frame.points.resize(1);
  convert(frame, msg);
  EXPECT_EQ(msg.data.size(), msg.point_step);
}
}  // namespace legged::sim
