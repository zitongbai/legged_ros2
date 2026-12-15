#include <gtest/gtest.h>
#include <fstream>
#include "legged_rl_controller/core/policy_runner.hpp"
namespace legged::core
{
TEST(Spec, ValidatePorts) {
  auto s = load_spec(std::filesystem::path(FIXTURES) / "gated.yaml");
  EXPECT_EQ(s.inputs.at(1).shape, (Shape{1, 1, 1, 2}));
  EXPECT_TRUE(s.has_gate);
  s.inputs.at(0).shape[1]++;
  EXPECT_THROW(OnnxPolicyRunner{s}, std::invalid_argument);
  s.inputs.at(0).shape[1]--;
  s.memory.at(0).out = "missing";
  EXPECT_THROW(OnnxPolicyRunner{s}, std::invalid_argument);
}
TEST(Spec, RejectMixedFrameHistory) {
  std::ifstream stream(std::filesystem::path(FIXTURES) / "gated.yaml");
  std::string data((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
  const auto start = data.find("terms:");
  data.replace(
    start, data.find('\n', start) - start,
    "history_layout: frame_major\n    terms: [{name: joint_pos}, {name: last_action, history: 3}]");
  const auto path = std::filesystem::current_path() / "bad_policy.yaml";
  std::ofstream(path) << data;
  EXPECT_THROW(load_spec(path), std::invalid_argument);
  std::filesystem::remove(path);
}

TEST(Spec, RejectMalformedOptionalParameters) {
  std::ifstream stream(std::filesystem::path(FIXTURES) / "gated.yaml");
  const std::string original((std::istreambuf_iterator<char>(stream)),
    std::istreambuf_iterator<char>());
  const auto path = std::filesystem::current_path() / "malformed.yaml";
  for (const auto & extra : {"intra_op_threads: typo", "dtt: 0.05", "dt: 0.1"}) {
    auto text = original;
    text.insert(text.find("  dt:"), std::string("  ") + extra + "\n");
    std::ofstream(path) << text;
    EXPECT_THROW(load_spec(path), std::exception);
  }
  std::filesystem::remove(path);
}

TEST(Spec, ScanGeometry) {
  std::ifstream stream(std::filesystem::path(FIXTURES) / "gated.yaml");
  std::string yaml((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
  const auto path = std::filesystem::current_path() / "scan_geometry.yaml";
  yaml.replace(
    yaml.find("center_offset_xy:"), std::string("center_offset_xy: [0.0, 0.0]").size(),
    "center_offset_xy: [1, 0]\n    size_xy: [0.1, 0]");
  std::ofstream(path) << yaml;
  EXPECT_FLOAT_EQ(load_spec(path).scan.center[0], 1.f);
  yaml.replace(yaml.find("[0.1, 0]"), 8, "[0.15, 0]");
  std::ofstream(path) << yaml;
  EXPECT_THROW(load_spec(path), std::invalid_argument);
  std::filesystem::remove(path);
}
}

namespace legged::core
{
TEST(Spec, GoalDistanceAndHistory) {
  std::ifstream stream(std::filesystem::path(FIXTURES) / "gated.yaml");
  std::string text((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
  const auto path = std::filesystem::current_path() / "goal.yaml";
  text.replace(
    text.find("joint_pos}", text.find("terms:")), 10,
    "goal_xy_heading, history: 5, params: {max_distance: 2.0}}");
  std::ofstream(path) << text;
  const auto spec = load_spec(path);
  EXPECT_TRUE(spec.need_goal && spec.need_anchor && !spec.need_velocity);
  EXPECT_EQ(spec.inputs.at(0).shape, (Shape{1, 20}));
  EXPECT_FLOAT_EQ(spec.goal_distance, 2);
  text.replace(text.find("2.0}"), 3, "0.0");
  std::ofstream(path) << text;
  EXPECT_THROW(load_spec(path), std::invalid_argument);
  std::filesystem::remove(path);
}
}
