#pragma once
#include <memory>
#include <optional>
#include "legged_rl_controller/core/offline_trajectory.hpp"
#include "legged_rl_controller/core/action_processor.hpp"
#include "legged_rl_controller/core/observation_assembler.hpp"
#include "legged_rl_controller/core/policy_runner.hpp"

namespace legged::core
{
class Policy
{
public:
  Policy() = default;
  void configure(
    PolicySpec spec, float safe_kd = 1.f,
    std::unique_ptr<PolicyRunner> runner = nullptr);
  explicit Policy(
    PolicySpec spec, float safe_kd = 1.f,
    std::unique_ptr<PolicyRunner> runner = nullptr);
  Policy(const Policy &) = delete;
  Policy & operator=(const Policy &) = delete;
  void reset();
  const PolicySpec & spec() const {return spec_;}
  const PolicyOutput & step(const RobotState & state, const ExternalInput & ext);
  const PolicyOutput & fault(const char * reason);

private:
  const char * check(const RobotState & state, const ExternalInput & ext) const;
  PolicySpec spec_;
  float safe_kd_ = 1.f;
  std::optional<ObservationAssembler> assembler_;
  ActionProcessor processor_{spec_};
  std::unique_ptr<PolicyRunner> runner_;
  Eigen::VectorXf last_, raw_;
  PolicyOutput out_;
  std::unique_ptr<OfflineTrajectoryPlayer> player_;
  std::vector<TrajectorySample> reference_;
  bool consumed_ = false;
  uint64_t last_scan_ = 0;
};
}
