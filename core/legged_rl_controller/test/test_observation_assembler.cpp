#include <gtest/gtest.h>
#include "legged_rl_controller/core/observation_assembler.hpp"
namespace legged::core
{
TEST(Assembly, VariableVelocityAndLayouts) {
  for (bool frame : {true, false}) {
    auto spec = load_spec(GO2_POLICY);
    auto & group = spec.inputs.at(0);
    group.frame_major = frame;
    EXPECT_EQ(group.shape, (Shape{1, 225}));
    ObservationAssembler a(spec);
    RobotState s;
    s.joint_pos = s.joint_vel = Eigen::VectorXf::Zero(12);
    ExternalInput e;
    e.has_velocity_cmd = true;
    e.velocity_cmd_age_s = 0;
    std::vector<TrajectorySample> refs;
    for (int i = 0; i < 5; ++i) {
      e.velocity_cmd.x() = i * 0.25f;
      const auto & v = a.assemble({s, e, s.joint_pos, refs, false})[0];
      for (int j = 0; j <= i; ++j) {
        EXPECT_FLOAT_EQ(v[frame ? 6 + 45 * (4 - i + j) : 30 + 3 * (4 - i + j)], j * 0.25f);
      }
    }
    e.velocity_cmd_age_s = 1;
    const auto & v = a.assemble({s, e, s.joint_pos, refs, false})[0];
    EXPECT_FLOAT_EQ(v[frame ? 186 : 42], 0);
  }
}
}

namespace legged::core
{
TEST(Assembly, GoalUsesAnchorYawAndRadialClip) {
  PolicySpec spec;
  spec.goal_distance = 2;
  InputSpec group{};
  group.frame_major = false;
  group.kind = InputSpec::Kind::Vector;
  group.shape = {1, 8};
  group.terms.push_back({Term::Goal, 4, 2, {1, 1, 1, 1}});
  spec.inputs.push_back(group);
  ObservationAssembler assembler(spec);
  RobotState s;
  ExternalInput e;
  e.anchor_pos_w = Eigen::Vector3f(10, 1, 9);
  e.anchor_quat_w = Eigen::AngleAxisf(1.57079633f, Eigen::Vector3f::UnitZ()) *
    Eigen::AngleAxisf(0.4f, Eigen::Vector3f::UnitY());
  e.goal_pos_w = Eigen::Vector3f(7, 5, -1);
  auto sample = [&]() {
      return assembler.assemble({s, e, s.joint_pos, {}, false})[0];
    };
  sample();
  e.anchor_pos_w = e.goal_pos_w;
  const auto values = sample();
  const float expected[] = {1.6f, 1.2f, -1, 0, 0, 0, -1, 0};
  for (int i = 0; i < 8; ++i) {
    EXPECT_NEAR(values[i], expected[i], 1e-5);
  }
}
}
