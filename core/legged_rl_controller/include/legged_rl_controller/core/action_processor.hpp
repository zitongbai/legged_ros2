#pragma once
#include "legged_rl_controller/core/types.hpp"
#include "legged_rl_controller/core/policy_spec.hpp"
namespace legged::core
{
class ActionProcessor
{
public:
  explicit ActionProcessor(const PolicySpec & spec)
  : spec_(spec) {}
  bool process(const Eigen::VectorXf & raw, PolicyOutput & output) const;

private:
  const PolicySpec & spec_;
};
}
