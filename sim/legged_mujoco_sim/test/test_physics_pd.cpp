#include <gtest/gtest.h>
#include <cmath>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <cstdio>
#include "legged_mujoco_sim/physics_engine.hpp"

namespace legged::sim
{
namespace
{
class Physics : public ::testing::Test
{
protected:
  void SetUp() override
  {
    cfg.model = "test_motors.xml";
    std::ofstream(cfg.model) <<
      R"(
<mujoco>
  <worldbody>
    <body name="root" pos="0 0 1">
      <freejoint/>
      <site name="imu" quat="0.70710678 0.70710678 0 0"/>
      <site name="other"/>
      <geom type="sphere" size="0.1"/>
      <body name="link">
        <joint name="a" type="hinge"/>
        <joint name="b" type="slide" axis="0 1 0"/>
        <geom type="box" size=".1 .1 .1"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="motor2" joint="b" ctrlrange="-4 5"/>
    <motor name="motor1" joint="a" ctrlrange="-2 2"/>
  </actuator>
  <sensor>
    <framequat name="attitude" objtype="site" objname="imu"/>
    <gyro name="gyro" site="imu"/>
    <accelerometer name="acc" site="imu"/>
    <accelerometer name="wrong" site="other"/>
  </sensor>
</mujoco>)";
    cfg.root = cfg.anchor = cfg.band_body = "root";
    cfg.stiffness = 100;
    cfg.height = 1.2;
    cfg.joints = {"a", "b"};
    cmd.header.stamp.sec = 1;
    cmd.joint_names = {"b", "a"};
    cmd.position = {0.5, -2};
    cmd.velocity = {1, 0};
    cmd.kp = {2, 10};
    cmd.kd = {1, 0};
    cmd.effort = {0.5, 1};
  }
  void TearDown() override {std::remove(cfg.model.c_str());}
  SimConfig cfg;
  Command cmd;
  const int64_t t = 1000000000;
};

TEST_F(Physics, TorqueMappingLimitsAndTimeout)
{
  PhysicsEngine engine(cfg);
  ASSERT_TRUE(engine.command(cmd, t));
  engine.step(t);
  EXPECT_EQ(engine.data()->time, 0);
  engine.held = false;
  engine.step(t);
  EXPECT_DOUBLE_EQ(engine.data()->ctrl[0], 2.5);
  EXPECT_DOUBLE_EQ(engine.data()->ctrl[1], -2);
  engine.step(t + 200000000);
  EXPECT_DOUBLE_EQ(engine.data()->ctrl[0], 0);
  EXPECT_DOUBLE_EQ(engine.data()->ctrl[1], 0);
}

TEST_F(Physics, InvalidCommandClearsTorque)
{
  PhysicsEngine engine(cfg);
  engine.held = false;
  ASSERT_TRUE(engine.command(cmd, t));
  cmd.kp[1] = -1;
  EXPECT_FALSE(engine.command(cmd, t));
  engine.step(t);
  EXPECT_DOUBLE_EQ(engine.data()->ctrl[0], 0);
  cmd.kp[1] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(engine.command(cmd, t));
  cmd.kp[1] = 2;
  std::swap(cmd.joint_names[0], cmd.joint_names[1]);
  EXPECT_FALSE(engine.command(cmd, t));
  cmd.kp.clear();
  EXPECT_FALSE(engine.command(cmd, t));
}

TEST_F(Physics, ResetAndElasticBand)
{
  PhysicsEngine engine(cfg);
  ASSERT_TRUE(engine.command(cmd, t));
  engine.held = false;
  engine.band = true;
  engine.step(t);
  EXPECT_NEAR(engine.data()->xfrc_applied[8], 20, 1e-10);
  engine.reset();
  EXPECT_TRUE(engine.held);
  EXPECT_FALSE(engine.band);
  EXPECT_DOUBLE_EQ(engine.data()->qpos[2], 1);
  EXPECT_DOUBLE_EQ(engine.data()->qvel[2], 0);
  engine.held = false;
  engine.step(t);
  EXPECT_DOUBLE_EQ(engine.data()->ctrl[0], 0);
}

TEST_F(Physics, HeldImuUsesSiteFrameAndRosQuaternion)
{
  cfg.imus = {{"primary", "imu_frame", "attitude", "gyro", "acc", ""}};
  PhysicsEngine engine(cfg);
  State state;
  Pose pose;
  state.header.stamp.sec = 42;
  engine.observe(state, pose);
  ASSERT_EQ(state.imus.size(), 1u);
  const auto & imu = state.imus[0];
  EXPECT_EQ(imu.header.frame_id, "imu_frame");
  EXPECT_EQ(imu.header.stamp.sec, 42);
  EXPECT_NEAR(imu.orientation.x, std::sqrt(0.5), 1e-8);
  EXPECT_NEAR(imu.orientation.w, std::sqrt(0.5), 1e-8);
  EXPECT_NEAR(imu.linear_acceleration.y, 9.81, 1e-8);
  EXPECT_NEAR(imu.linear_acceleration.z, 0, 1e-8);
  cfg.imus[0].acc = "wrong";
  EXPECT_THROW(PhysicsEngine{cfg}, std::invalid_argument);
}

TEST_F(Physics, RejectFutureStaleAndMissingMotors)
{
  PhysicsEngine engine(cfg);
  EXPECT_FALSE(engine.command(cmd, t - 1));
  EXPECT_FALSE(engine.command(cmd, t + 200000000));
  cmd.joint_names = {"a", "a"};
  EXPECT_FALSE(engine.command(cmd, t));
  cmd.joint_names = {"a", "b"};
  EXPECT_TRUE(engine.command(cmd, t));
}

TEST_F(Physics, RejectUnknownOrRepeatedBindings)
{
  cfg.joints = {"a", "a"};
  EXPECT_THROW(PhysicsEngine{cfg}, std::invalid_argument);
  cfg.joints = {"a", "missing"};
  EXPECT_THROW(PhysicsEngine{cfg}, std::invalid_argument);
}
}
}  // namespace legged::sim
