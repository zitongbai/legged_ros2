#pragma once
#include <string>
#include <vector>

namespace legged::sim
{
struct ImuConfig
{
  std::string name, frame, quat, gyro, acc, topic;
};

struct SimConfig
{
  std::string model, arena, keyframe, root, anchor, band_body;
  std::vector<std::string> joints;
  std::vector<ImuConfig> imus;
  double dt{0.001}, timeout{0.1}, height{0}, stiffness{0}, damping{0};
  int publish_every{2};
  bool band{false}, clock{false}, speculative{false};
};
SimConfig load_config(const std::string & path);
}  // namespace legged::sim
