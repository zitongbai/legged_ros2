#include "legged_rl_controller/core/action_processor.hpp"
#include <algorithm>
namespace legged::core
{
bool ActionProcessor::process(const Eigen::VectorXf & raw, PolicyOutput & output) const
{
  if (!raw.allFinite() || static_cast<size_t>(raw.size()) != spec_.joints.size() ||
    raw.size() != output.joint_pos_target.size()) {return false;}
  for (size_t i = 0; i < spec_.joints.size(); ++i) {
    auto x = std::clamp(raw[i], spec_.action_clip[0], spec_.action_clip[1]);
    output.joint_pos_target[i] = spec_.scale[i] * x + spec_.offset[i];
    output.joint_kp[i] = spec_.kp[i];
    output.joint_kd[i] = spec_.kd[i];
  }
  return output.joint_pos_target.allFinite();
}
}
