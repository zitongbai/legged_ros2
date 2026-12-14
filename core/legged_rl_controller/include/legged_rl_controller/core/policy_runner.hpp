#pragma once
#include <memory>
#include "legged_rl_controller/core/policy_spec.hpp"
#include "legged_rl_controller/core/types.hpp"
namespace legged::core
{
class PolicyRunner
{
public:
  virtual ~PolicyRunner() = default;
  virtual void reset() = 0;
  virtual bool infer(const Tensors & inputs, Eigen::VectorXf & actions) = 0;
};
class OnnxPolicyRunner final : public PolicyRunner
{
public:
  explicit OnnxPolicyRunner(const PolicySpec & spec);
  ~OnnxPolicyRunner() override;
  void reset() override;
  bool infer(const Tensors & inputs, Eigen::VectorXf & actions) override;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
