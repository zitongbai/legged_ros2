#include <gtest/gtest.h>
#include "legged_rl_controller/core/policy.hpp"
namespace legged::core
{
TEST(Policy, Go2Onnx) {
  Policy p(load_spec(GO2_POLICY));
  RobotState s;
  s.valid = true;
  s.joint_pos = Eigen::Map<const Eigen::VectorXf>(p.spec().defaults.data(), 12);
  s.joint_vel = Eigen::VectorXf::Zero(12);
  auto first = p.step(s, {});
  ASSERT_FALSE(first.safety_triggered);
  EXPECT_TRUE(first.joint_pos_target.allFinite());
  EXPECT_TRUE(first.joint_kp.isConstant(25));
  s.joint_pos[0] = NAN;
  EXPECT_TRUE(p.step(s, {}).safety_triggered);
  s.joint_pos[0] = 0.1f;
  EXPECT_TRUE(p.step(s, {}).safety_triggered);
  p.reset();
  EXPECT_TRUE(first.joint_pos_target.isApprox(p.step(s, {}).joint_pos_target));
}

TEST(Policy, G1AmpFlatOnnx) {
  Policy p;
  p.configure(load_spec(G1_POLICY));
  const auto & spec = p.spec();
  ASSERT_EQ(spec.inputs.size(), 1u);
  EXPECT_EQ(spec.inputs.front().name, "obs");
  EXPECT_EQ(spec.inputs.front().shape, (Shape{1, 495}));
  EXPECT_EQ(spec.output, "actions");
  EXPECT_DOUBLE_EQ(spec.dt, 0.02);
  ASSERT_EQ(spec.joints.size(), 29u);

  RobotState state;
  state.valid = true;
  state.joint_pos = Eigen::Map<const Eigen::VectorXf>(spec.defaults.data(), 29);
  state.joint_vel = Eigen::VectorXf::Zero(29);
  ExternalInput input;
  input.has_velocity_cmd = true;
  input.velocity_cmd_age_s = 0.0;
  input.velocity_cmd.x() = 0.5f;
  for (int i = 0; i < 10; ++i) {
    const auto & out = p.step(state, input);
    ASSERT_FALSE(out.safety_triggered) << out.safety_reason;
    ASSERT_EQ(out.joint_pos_target.size(), 29);
    EXPECT_TRUE(out.joint_pos_target.allFinite());
  }
}

// Deterministic ONNX cell: h_out=h_in+gate*flatten(terrain), actions=obs+h_out.
TEST(Policy, ScanGateMemoryAndTimeout) {
  Policy p(load_spec(std::filesystem::path(FIXTURES) / "gated.yaml"), 0.7f);
  RobotState s;
  s.valid = true;
  s.joint_pos = s.joint_vel = Eigen::VectorXf::Zero(2);
  ExternalInput e;
  float scan[] = {1.3282f, -10};
  e.has_height_scan = true;
  e.height_scan_size = 2;
  e.height_scan_age_s = 0;
  e.height_scan_data = scan;
  auto first = p.step(s, e);
  ASSERT_FALSE(first.safety_triggered);
  EXPECT_TRUE(first.perception_gate);
  EXPECT_NEAR(first.joint_pos_target[0], 0.5, 1e-5);
  EXPECT_FLOAT_EQ(first.joint_pos_target[1], -1);
  EXPECT_FALSE(p.step(s, e).perception_gate);
  ++e.height_scan_seq;
  EXPECT_NEAR(p.step(s, e).joint_pos_target[0], 1, 1e-5);
  e.height_scan_age_s = 0.3;
  auto out = p.step(s, e);
  EXPECT_TRUE(out.safety_triggered);
  EXPECT_TRUE(out.joint_kp.isZero());
  EXPECT_TRUE(out.joint_kd.isConstant(0.7f));
  e.height_scan_age_s = 0;
  EXPECT_TRUE(p.step(s, e).safety_triggered);
  p.reset();
  EXPECT_NEAR(p.step(s, e).joint_pos_target[0], 0.5, 1e-5);
}
}

namespace legged::core
{
TEST(Policy, LstmStateAndReconfigure) {
  Policy p;
  RobotState s;
  EXPECT_TRUE(p.step(s, {}).safety_triggered);
  p.configure(load_spec(std::filesystem::path(FIXTURES) / "lstm.yaml"));
  s.joint_pos = s.joint_vel = Eigen::VectorXf::Zero(2);
  s.valid = true;
  // Zero weights, candidate bias 1. Input, forget and output gates equal 0.5.
  float cell = 0;
  for (int i = 0; i < 4; ++i) {
    cell = 0.5f * (cell + std::tanh(1.f));
    auto & out = p.step(s, {});
    ASSERT_FALSE(out.safety_triggered);
    EXPECT_NEAR(out.joint_pos_target[0], 0.5f * std::tanh(cell), 1e-6);
  }
  p.reset();
  EXPECT_NEAR(p.step(s, {}).joint_pos_target[0], 0.5f * std::tanh(0.5f * std::tanh(1.f)), 1e-6);
  p.configure(load_spec(GO2_POLICY));
  EXPECT_EQ(p.spec().joints.size(), 12u);
  EXPECT_TRUE(p.step(s, {}).safety_triggered);
}

TEST(Policy, NonfiniteMemoryRejected) {
  auto spec = load_spec(std::filesystem::path(FIXTURES) / "gated.yaml");
  OnnxPolicyRunner runner(spec);
  Eigen::VectorXf actions(2);
  EXPECT_FALSE(runner.infer({{0, 0}, {NAN, 0}, {1}}, actions));
  runner.reset();
  ASSERT_TRUE(runner.infer({{0, 0}, {0, 0}, {1}}, actions));
  EXPECT_TRUE(actions.isZero());
}

TEST(Policy, FaultOnNaNActionOrException) {
  class BadRunner : public PolicyRunner
  {
public:
    void reset() override {}
    bool infer(const Tensors &, Eigen::VectorXf & actions) override
    {
      if (calls++) {throw std::runtime_error("inference failed");}
      actions.setConstant(NAN);
      return true;
    }
    int calls = 0;
  };
  Policy p(load_spec(GO2_POLICY), 1.f, std::make_unique<BadRunner>());
  RobotState s;
  s.valid = true;
  s.joint_pos = s.joint_vel = Eigen::VectorXf::Zero(12);
  EXPECT_EQ(p.step(s, {}).safety_reason, "invalid_output");
  EXPECT_EQ(p.step(s, {}).safety_reason, "invalid_output");
  p.reset();
  EXPECT_EQ(p.step(s, {}).safety_reason, "inference_exception");
}
}
