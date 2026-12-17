#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <thread>
#include "legged_mujoco_sim/core/physics_engine.hpp"
#include "legged_mujoco_sim/sensors/height_scanner.hpp"
#include "legged_mujoco_sim/sensors/lidar.hpp"

namespace legged::sim
{
namespace
{
class Sensors : public ::testing::Test
{
protected:
  void SetUp() override
  {
    std::ofstream("sensor_robot.xml") <<
      R"(
<mujoco>
  <worldbody>
    <body name="base" pos="0 0 1">
      <freejoint/>
      <geom type="sphere" size=".25" group="3"/>
      <site name="imu" pos="0.12 0.23 0.05" euler="10 20 30"/>
    </body>
  </worldbody>
  <sensor>
    <accelerometer site="imu" name="acc"/>
    <gyro site="imu" name="gyro"/>
  </sensor>
</mujoco>)";
    std::ofstream("sensor_scene.xml") <<
      R"(
<mujoco>
  <worldbody>
    <geom type="plane" size="0 0 .1"/>
    <geom type="box" pos="0 .5 .1" size=".1 .1 .1"/>
    <geom type="box" pos="2 0 1" size=".01 5 5"/>
  </worldbody>
</mujoco>)";
    std::ofstream("sensor_calib.yaml") <<
      R"(
mount_frame: base
lidar_acc_unit: m_s2
mount_to_lidar_imu:
  xyz: [0.12, 0.23, 0.05]
  rpy: [0.1, -0.2, 0.3]
lidar_imu_to_cloud:
  xyz: [0.03, 0, 0]
  rpy: [0, 0, 0]
)";
    std::ofstream("sensor_grid.yaml") <<
      R"(
legged_elevation:
  ros__parameters:
    frame_id: base
    alignment: yaw
    size_xy: [1.0, 1.0]
    center_offset_xy: [0.5, 0.0]
    resolution: 0.5
)";
    SimConfig cfg;
    cfg.model = "sensor_robot.xml";
    cfg.arena = "sensor_scene.xml";
    cfg.root = cfg.anchor = "base";
    engine = std::make_unique<PhysicsEngine>(cfg);
  }

  void TearDown() override
  {
    std::remove("sensor_robot.xml");
    std::remove("sensor_scene.xml");
    std::remove("sensor_grid.yaml");
    std::remove("sensor_calib.yaml");
  }

  std::unique_ptr<PhysicsEngine> engine;
};

TEST_F(Sensors, PlaceOnTerrainThenResetToKeyframe)
{
  engine->held = false;
  engine->step(1);
  const auto before = engine->generation();
  ASSERT_TRUE(engine->place(0, .5, 1.2));
  EXPECT_TRUE(engine->held);
  EXPECT_EQ(engine->generation(), before + 1);
  const auto * d = engine->data();
  EXPECT_NEAR(d->qpos[2], .452, 1e-8);
  EXPECT_NEAR(d->qpos[6], std::sin(.6), 1e-8);
  EXPECT_EQ(mju_norm(d->qvel, 6), 0);
  EXPECT_FALSE(engine->place(NAN, 0, 0));
  EXPECT_EQ(engine->generation(), before + 1);
  ASSERT_TRUE(engine->place(-1, 0, 0));
  EXPECT_NEAR(engine->data()->qpos[2], .252, 1e-8);
  engine->reset();
  EXPECT_DOUBLE_EQ(engine->data()->qpos[2], 1);
}

TEST_F(Sensors, ClosedYawGridExcludesRobotAndPreservesRawHeight)
{
  HeightScanner scanner("sensor_grid.yaml");
  BodyState anchor;
  anchor.position = {0, 0, 1};
  anchor.orientation = {std::sqrt(0.5), 0, 0, std::sqrt(0.5)};
  std::vector<float> heights;
  std::vector<Vector3> hits;
  ASSERT_TRUE(scanner.scan(engine->model(), engine->data(), anchor, heights, &hits));
  ASSERT_EQ(heights.size(), 9u);
  ASSERT_EQ(hits.size(), heights.size());
  for (size_t i = 0; i < heights.size(); ++i) {
    EXPECT_FLOAT_EQ(heights[i], i == 4 ? 0.8f : 1.0f);
    EXPECT_NEAR(hits[i][0], 0.5 - (i / 3) * 0.5, 1e-6);
    EXPECT_NEAR(hits[i][1], (i % 3) * 0.5, 1e-6);
    EXPECT_NEAR(hits[i][2], 1.0 - heights[i], 1e-6);
  }
}

TEST_F(Sensors, LidarAccelerationMatchesOffsetSiteUnderRotation)
{
  const auto * m = engine->model();
  Data data(mj_makeData(m), mj_deleteData);
  auto * d = data.get();
  // Set the physical reference site to the independently composed URDF rotation.
  const mjtNum angles[] = {0.3, -0.2, 0.1};
  mju_euler2Quat(m->site_quat, angles, "zyx");
  d->qvel[0] = 0.3;
  d->qvel[3] = 0.6;
  d->qvel[4] = -0.4;
  d->qvel[5] = 2;
  d->xfrc_applied[6 + 3] = 4.0;
  mj_forward(m, d);
  Lidar sensor(m, LidarConfig{}, "sensor_calib.yaml");
  const auto imu = sensor.capture(d, 1, false);
  for (int i = 0; i < 3; ++i) {
    EXPECT_NEAR(imu.linear_acceleration[i], d->sensordata[i], 1e-8);
    EXPECT_NEAR(imu.angular_velocity[i], d->sensordata[i + 3], 1e-8);
  }
  const auto rest = sensor.capture(d, 2, true);
  EXPECT_NEAR(mju_norm3(rest.linear_acceleration.data()), 9.81, 1e-8);
  EXPECT_DOUBLE_EQ(mju_norm3(rest.angular_velocity.data()), 0);
}

TEST_F(Sensors, ResetDiscardsPartialCloudAndRestartsOffsets)
{
  LidarConfig cfg;
  cfg.pattern = "spinning";
  cfg.slices = 2;
  cfg.points_per_second = 800;
  Lidar sensor(engine->model(), cfg, "sensor_calib.yaml");
  sensor.capture(engine->data(), 1, true);
  sensor.reset();
  sensor.capture(engine->data(), 100, true);
  sensor.capture(engine->data(), 200, true);
  Cloud frame;
  for (int tries = 0; tries < 200 && !sensor.take(frame); ++tries) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_EQ(frame.stamp_ns, 100);
  ASSERT_FALSE(frame.points.empty());
  EXPECT_EQ(frame.points.front().offset_ns, 0);
  EXPECT_EQ(frame.points.back().offset_ns, 100);
  for (const auto & p : frame.points) {
    EXPECT_LT(p.ring, cfg.lines);
    EXPECT_TRUE(std::isfinite(p.x + p.y + p.z));
  }
  cfg.slices = 0;
  EXPECT_THROW((Lidar{engine->model(), cfg, "sensor_calib.yaml"}), std::invalid_argument);
}
}
}  // namespace legged::sim
