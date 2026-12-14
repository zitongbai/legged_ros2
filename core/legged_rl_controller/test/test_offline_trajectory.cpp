#include <gtest/gtest.h>
#include <fstream>
#include "legged_rl_controller/core/policy.hpp"
#include "legged_rl_controller/core/math_utils.hpp"
namespace legged::core
{
TEST(Trajectory, ReorderInterpolateAndHold) {
  auto spec = load_spec(std::filesystem::path(FIXTURES) / "tracking.yaml");
  OfflineTrajectoryPlayer player(spec);
  Quat yaw(Eigen::AngleAxisf(std::acos(0.f), Vec3::UnitZ()));
  player.reset(Vec3(3, 5, 1), yaw);
  TrajectorySample frame(2);
  player.sample(0.02, frame);
  EXPECT_TRUE(frame.joint_pos.isApprox(Eigen::Vector2f(2, 4)));
  EXPECT_TRUE(frame.joint_vel.isApprox(Eigen::Vector2f(20, 40)));
  EXPECT_TRUE(frame.pos.isApprox(Vec3(3, 6, 2)));
  EXPECT_TRUE((frame.quat * Vec3::UnitX()).isApprox(Vec3(-0.707107f, 0.707107f, 0)));
  player.advance(10);
  player.sample(0, frame);
  EXPECT_TRUE(frame.pos.isApprox(Vec3(3, 7, 3)));
  EXPECT_TRUE(frame.joint_pos.isApprox(Eigen::Vector2f(3, 6)));
  player.reset(Vec3::Zero(), Quat::Identity());
  player.sample(0, frame);
  EXPECT_TRUE(frame.pos.isZero());
  spec.joints[0] = "unknown";
  EXPECT_THROW(OfflineTrajectoryPlayer{spec}, std::invalid_argument);
}

TEST(Trajectory, ReferenceWindowAndRelativeAnchor) {
  auto spec = load_spec(std::filesystem::path(FIXTURES) / "tracking.yaml");
  ASSERT_TRUE(spec.need_anchor);
  EXPECT_FALSE(spec.need_odom);
  OfflineTrajectoryPlayer player(spec);
  ObservationAssembler assembler(spec);
  ExternalInput e;
  e.has_anchor_pose = true;
  e.anchor_pose_age_s = 0;
  e.anchor_pos_w = Vec3(4, -3, 2);
  e.anchor_quat_w = Quat(Eigen::AngleAxisf(std::acos(0.f), Vec3::UnitZ()));
  player.reset(e.anchor_pos_w, e.anchor_quat_w);
  std::vector<TrajectorySample> window(2, TrajectorySample(2));
  player.sample(0, window[0]);
  player.sample(0.02, window[1]);
  RobotState s;
  s.valid = true;
  s.joint_pos = s.joint_vel = Eigen::VectorXf::Zero(2);
  const auto & obs = assembler.assemble({s, e, s.joint_pos, window, false})[0];
  std::vector<float> expected = {1, 2, 10, 20, 2, 4, 20, 40, 0, 0, 0, 1, 0, 1,
    1, 0, 0, 1, 0, 0, 0.707107f, -0.707107f, 0.707107f, 0.707107f, 0, 0};
  ASSERT_EQ(expected.size(), obs.size());
  for (size_t i = 0; i < obs.size(); ++i) {
    EXPECT_NEAR(obs[i], expected[i], 1e-5) << i;
  }

  // The test graph returns current q[0] and the next relative anchor x.
  Policy p(spec);
  EXPECT_TRUE(p.step(s, e).joint_pos_target.isApprox(Eigen::Vector2f(1, 1)));
  EXPECT_TRUE(p.step(s, e).joint_pos_target.isApprox(Eigen::Vector2f(2, 2)));
  EXPECT_TRUE(p.step(s, e).joint_pos_target.isApprox(Eigen::Vector2f(3, 2)));
  e.anchor_pose_age_s = 0.3;
  EXPECT_TRUE(p.step(s, e).safety_triggered);
  e.anchor_pose_age_s = 0;
  e.anchor_pos_w.x() += 10;
  p.reset();
  EXPECT_TRUE(p.step(s, e).joint_pos_target.isApprox(Eigen::Vector2f(1, 1)));
}

TEST(Trajectory, RootAnchorUsesOdometry) {
  const auto fixtures = std::filesystem::path(FIXTURES);
  std::ifstream source(fixtures / "tracking.yaml");
  std::string text((std::istreambuf_iterator<char>(source)), std::istreambuf_iterator<char>());
  text.replace(text.find("pelvis"), 6, "torso");
  const auto path = std::filesystem::current_path() / "root_tracking.yaml";
  std::ofstream(path) << text;
  auto spec = load_spec(path);
  std::filesystem::remove(path);
  EXPECT_TRUE(spec.need_odom);
  EXPECT_FALSE(spec.need_anchor);
  spec.model = fixtures / spec.model.filename();
  spec.motion = fixtures / spec.motion.filename();
  Policy p(spec);
  RobotState s;
  s.valid = true;
  s.joint_pos = s.joint_vel = Eigen::VectorXf::Zero(2);
  ExternalInput e;
  e.has_anchor_pose = true;
  EXPECT_EQ(p.step(s, e).safety_reason, "invalid_odom");
  e.has_anchor_pose = false;
  e.has_odom = true;
  e.odom_age_s = 0;
  e.root_pos_w = Vec3(20, -5, 0);
  p.reset();
  EXPECT_TRUE(p.step(s, e).joint_pos_target.isApprox(Eigen::Vector2f(1, 1)));
  e.root_pos_w.x() += 1;
  EXPECT_TRUE(p.step(s, e).joint_pos_target.isApprox(Eigen::Vector2f(2, 1)));
  e.odom_age_s = 2;
  EXPECT_EQ(p.step(s, e).safety_reason, "invalid_odom");
}

TEST(Trajectory, YawOnlyAlignmentAndBadTiming) {
  auto spec = load_spec(std::filesystem::path(FIXTURES) / "tracking.yaml");
  const auto path = std::filesystem::current_path() / "rotated.yaml";
  spec.motion = path;
  std::ofstream(path) <<
    R"(fps: 25
joint_names: [a, b]
anchor_body: torso
num_frames: 1
joint_pos: [[1, 2]]
joint_vel: [[0, 0]]
anchor_pos_w: [[1, 0, 0]]
anchor_quat_xyzw: [[0, 0, 1, 1]]
)";
  OfflineTrajectoryPlayer player(spec);
  std::filesystem::remove(path);
  const Quat tilt(Eigen::AngleAxisf(0.5f, Vec3::UnitX()));
  player.reset(Vec3::Ones(), tilt);
  TrajectorySample sample(2);
  player.sample(1, sample);
  EXPECT_TRUE(sample.pos.isApprox(Vec3::Ones()));
  EXPECT_TRUE(sample.quat.isApprox(Quat::Identity(), 1e-5f));
  EXPECT_THROW(player.sample(NAN, sample), std::invalid_argument);
  EXPECT_THROW(player.advance(-0.01), std::invalid_argument);
}
}
