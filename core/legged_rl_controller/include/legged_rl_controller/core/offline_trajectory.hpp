#pragma once
#include "legged_rl_controller/core/policy_spec.hpp"
#include "legged_rl_controller/core/types.hpp"
namespace legged::core
{
class OfflineTrajectoryPlayer
{
public:
  explicit OfflineTrajectoryPlayer(const PolicySpec & spec);
  void reset(const Eigen::Vector3f & position, const Eigen::Quaternionf & rotation);
  void sample(double offset_s, TrajectorySample & out) const;
  void advance(double dt_s);

private:
  double dt_, end_, cursor_ = 0;
  std::vector<TrajectorySample> frames_;
  Eigen::Vector3f translation_{Eigen::Vector3f::Zero()};
  Eigen::Quaternionf rotation_{Eigen::Quaternionf::Identity()};
};
}
