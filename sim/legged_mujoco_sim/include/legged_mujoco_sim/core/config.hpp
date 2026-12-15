#pragma once
#include <functional>
#include <string>
#include <vector>

namespace legged::sim
{
struct ImuConfig
{
  std::string name, frame, quat, gyro, acc;
};

struct SimConfig
{
  std::string model, arena, keyframe, root, anchor, band_body;
  std::vector<std::string> joints;
  std::vector<ImuConfig> imus;
  double dt{0.001}, timeout{0.1}, height{0}, stiffness{0}, damping{0};
  bool band{false}, speculative{false};
};
using PackageResolver = std::function<std::string(const std::string &)>;
SimConfig load_config(
  const std::string & path, const std::string & scene = "",
  const PackageResolver & package = {});
}  // namespace legged::sim
