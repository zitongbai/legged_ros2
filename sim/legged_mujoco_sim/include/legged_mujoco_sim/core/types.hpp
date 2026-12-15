#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace legged::sim
{
using Vector3 = std::array<double, 3>;
using Quaternion = std::array<double, 4>;  // MuJoCo order w, x, y, z.

struct Command
{
  int64_t stamp_ns{0};
  std::vector<std::string> joint_names;
  std::vector<double> position, velocity, effort, kp, kd;
};

struct ImuData
{
  Quaternion orientation{};
  Vector3 angular_velocity{}, linear_acceleration{};
};

struct BodyState
{
  Vector3 position{};
  Quaternion orientation{};
  Vector3 linear_velocity{}, angular_velocity{};  // Local axes at the body origin.
};

struct State
{
  std::vector<double> position, velocity, effort;
  std::vector<ImuData> imus;
  BodyState root, anchor;
};
}  // namespace legged::sim
