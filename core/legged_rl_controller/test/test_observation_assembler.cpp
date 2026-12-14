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
