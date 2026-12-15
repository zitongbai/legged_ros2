#include "legged_rl_controller/core/policy.hpp"
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace legged::core
{
Policy::Policy(PolicySpec spec, float safe_kd, std::unique_ptr<PolicyRunner> runner)
{
  configure(std::move(spec), safe_kd, std::move(runner));
}
void Policy::configure(PolicySpec spec, float safe_kd, std::unique_ptr<PolicyRunner> runner)
{
  runner_.reset();
  player_.reset();
  reference_.clear();
  spec_ = std::move(spec);
  safe_kd_ = safe_kd;
  last_.resize(spec_.joints.size());
  raw_.resize(last_.size());
  assembler_.emplace(spec_);
  if (!std::isfinite(safe_kd_) || safe_kd_ < 0) {throw std::invalid_argument("Invalid damping");}
  if (!spec_.motion.empty()) {
    player_ = std::make_unique<OfflineTrajectoryPlayer>(spec_);
    for (size_t i = 0; i < spec_.lookahead.size(); ++i) {
      reference_.emplace_back(spec_.joints.size());
    }
  }
  runner_ = runner ? std::move(runner) : std::make_unique<OnnxPolicyRunner>(spec_);
  out_.safety_reason.reserve(64);
  out_.joint_pos_target.resize(last_.size());
  out_.joint_kp.resize(last_.size());
  out_.joint_kd.resize(last_.size());
  reset();
}
void Policy::reset()
{
  if (!runner_) {throw std::logic_error("Policy is not configured");}
  consumed_ = false;
  out_.safety_triggered = false;
  out_.safety_reason.clear();
  last_.setZero();
  assembler_->reset();
  runner_->reset();
}
const PolicyOutput & Policy::fault(const char * reason)
{
  if (!out_.safety_triggered) {out_.safety_reason = reason;}
  out_.safety_triggered = true;
  out_.joint_pos_target.setZero();
  out_.joint_kp.setZero();
  out_.joint_kd.setConstant(safe_kd_);
  return out_;
}
const char * Policy::check(const RobotState & s, const ExternalInput & e) const
{
  auto valid = [](const auto & q) {return std::abs(q.squaredNorm() - 1.f) < 1e-3f;};
  auto fresh = [](double age, double ttl) {return age >= 0 && age <= ttl;};
  if (!s.valid || s.joint_pos.size() != last_.size() || s.joint_vel.size() != last_.size() ||
    !s.joint_pos.allFinite() || !s.joint_vel.allFinite() || !s.root_ang_vel_b.allFinite() ||
    !valid(s.root_quat)) {return "invalid_state";}
  if (spec_.need_velocity && e.has_velocity_cmd && !e.velocity_cmd.allFinite()) {
    return "invalid_velocity";
  }
  if (spec_.need_odom && (!e.has_odom || !fresh(e.odom_age_s, spec_.odom_timeout) ||
    !valid(e.root_quat_w) || !e.root_pos_w.allFinite() || !e.root_lin_vel_b.allFinite()))
  {
    return "invalid_odom";
  }
  if (spec_.need_anchor &&
    (!e.has_anchor_pose || !fresh(e.anchor_pose_age_s, spec_.anchor_timeout) ||
    !valid(e.anchor_quat_w) || !e.anchor_pos_w.allFinite())) {return "invalid_anchor";}
  if (spec_.need_goal && (!e.has_goal || !e.goal_pos_w.allFinite() || !valid(e.goal_quat_w))) {
    return "invalid_goal";
  }
  if (spec_.scan.nx) {
    if (!e.has_height_scan || !fresh(e.height_scan_age_s, spec_.scan.timeout)) {
      return "scan_timeout";
    }
    if (!e.height_scan_data || e.height_scan_size != spec_.scan.nx * spec_.scan.ny) {
      return "scan_size";
    }
    for (size_t i = 0; i < e.height_scan_size; ++i) {
      if (!std::isfinite(e.height_scan_data[i])) {return "invalid_scan";}
    }
  }
  return nullptr;
}

const PolicyOutput & Policy::step(const RobotState & s, const ExternalInput & e)
{
  if (!runner_) {return fault("unconfigured");}
  out_.perception_gate = false;
  out_.inference_time_ms = 0;
  if (out_.safety_triggered) {return out_;}
  if (auto error = check(s, e)) {return fault(error);}
  try {
    if (player_) {
      if (!consumed_) {
        player_->reset(
          spec_.need_anchor ? e.anchor_pos_w : e.root_pos_w,
          spec_.need_anchor ? e.anchor_quat_w : e.root_quat_w);
      }
      for (size_t i = 0; i < reference_.size(); ++i) {
        player_->sample(spec_.lookahead[i], reference_[i]);
      }
    }
    const bool gate = spec_.has_gate && (!consumed_ || e.height_scan_seq != last_scan_);
    const auto & tensors = assembler_->assemble({s, e, last_, reference_, gate});
    for (const auto & tensor:tensors) {
      for (float x:tensor) {
        if (!std::isfinite(x)) {
          return fault("invalid_observation");
        }
      }
    }
    using Clock = std::chrono::steady_clock;
    auto start = Clock::now();
    out_.perception_gate = gate;
    const bool ok = runner_->infer(tensors, raw_);
    out_.inference_time_ms = std::chrono::duration<float, std::milli>(Clock::now() - start).count();
    if (!ok || !processor_.process(raw_, out_)) {return fault("invalid_output");}
    last_ = raw_;
    consumed_ = true;
    last_scan_ = e.height_scan_seq;
    if (player_) {player_->advance(spec_.dt);}
    return out_;
  } catch (const std::exception &) {
    return fault("inference_exception");
  }
}
}
