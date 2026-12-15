#pragma once
#include <array>
#include <filesystem>
#include <functional>
#include <limits>
#include <string>
#include <vector>
#include <cstdint>

namespace legged::core
{
using Shape = std::vector<int64_t>;
using Range = std::array<float, 2>;
constexpr float limit = std::numeric_limits<float>::max();
enum class Term
{
  Angular, Linear, Gravity, Orientation, Velocity, Position, RelativePosition, Speed,
  Action, Goal, Motion, AnchorPosition, AnchorOrientation
};
struct TermSpec
{
  Term type;
  size_t width, history;
  std::vector<float> scale;
  Range clip{-limit, limit};
};
struct InputSpec
{
  enum class Kind {Vector, Height, Gate};
  std::string name;
  Kind kind;
  Shape shape;
  bool frame_major = false;
  std::vector<TermSpec> terms;
};
struct MemorySpec
{
  std::string in, out;
  Shape shape;
};
struct ScanSpec
{
  std::string frame;
  size_t nx = 0, ny = 0;
  float resolution = 0, offset = 0;
  std::array<float, 2> center{};
  Range clip{-limit, limit};
  double timeout = 0;
};
struct PolicySpec
{
  std::filesystem::path model, motion;
  double dt = 0;
  int threads = 1;
  std::string root, anchor, output;
  std::vector<std::string> joints;
  std::vector<float> defaults, kp, kd, scale, offset;
  Range action_clip{-limit, limit};
  std::vector<MemorySpec> memory;
  std::vector<InputSpec> inputs;
  std::vector<double> lookahead;
  ScanSpec scan;
  bool has_gate = false, need_odom = false, need_anchor = false, need_velocity = false;
  bool need_goal = false;
  float goal_distance = 0;
  double velocity_timeout = 0.5, odom_timeout = 0.2, anchor_timeout = 0.2;
  std::array<Range, 3> ranges{};
};
using Resolve = std::function<std::filesystem::path(const std::string &)>;
PolicySpec load_spec(const std::filesystem::path & file, const Resolve & resolve = {});
size_t elements(const Shape & shape);
}
