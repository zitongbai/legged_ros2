#pragma once
#include "legged_rl_controller/core/types.hpp"
#include "legged_rl_controller/core/policy_spec.hpp"
#include "legged_rl_controller/core/observation_history.hpp"
namespace legged::core
{
struct ObservationContext
{
  const RobotState & robot;
  const ExternalInput & ext;
  const Eigen::VectorXf & last_action;
  const std::vector<TrajectorySample> & reference;
  bool gate;
};
class ObservationAssembler
{
public:
  explicit ObservationAssembler(const PolicySpec & spec);
  void reset() {first_ = true;}
  const Tensors & assemble(const ObservationContext & ctx);

private:
  void gather(Term type, const ObservationContext & ctx, float * dst) const;
  const PolicySpec & spec_;
  Tensors inputs_;
  std::vector<ObservationHistory> histories_;
  std::vector<float> scratch_;
  bool first_ = true;
};
}
