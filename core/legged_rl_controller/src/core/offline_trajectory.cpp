#include "legged_rl_controller/core/offline_trajectory.hpp"
#include "legged_rl_controller/core/math_utils.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <set>
#include <unordered_map>

namespace legged::core
{
OfflineTrajectoryPlayer::OfflineTrajectoryPlayer(const PolicySpec & spec)
{
  const auto file = YAML::LoadFile(spec.motion.string());
  std::set<std::string> fields{"dt", "fps", "num_frames", "anchor_body", "joint_names",
    "joint_pos", "joint_vel", "anchor_pos_w", "anchor_quat_xyzw"};
  for (const auto & field : file) {
    const auto key = field.first.as<std::string>();
    if (!fields.erase(key)) {throw std::invalid_argument("Unexpected motion field " + key);}
  }
  if (bool(file["dt"]) == bool(file["fps"])) {
    throw std::invalid_argument("Specify exactly one of dt and fps in trajectory");
  }
  dt_ = file["dt"] ? file["dt"].as<double>() : 1.0 / file["fps"].as<double>();
  const auto count = file["num_frames"].as<size_t>();
  end_ = dt_ * (count ? count - 1 : 0);
  if (!count || !std::isfinite(dt_) || !std::isfinite(end_) || dt_ <= 0 ||
    file["anchor_body"].as<std::string>() != spec.anchor)
  {
    throw std::invalid_argument("Invalid motion timing or anchor");
  }
  const auto names = file["joint_names"].as<std::vector<std::string>>();
  const auto n = spec.joints.size();
  if (names.size() != n) {throw std::invalid_argument("Motion joint count mismatch");}
  std::unordered_map<std::string, size_t> index;
  for (size_t i = 0; i < n; ++i) {
    index.emplace(names[i], i);
  }
  std::vector<size_t> order;
  for (const auto & name : spec.joints) {
    if (!index.count(name)) {throw std::invalid_argument("Missing motion joint: " + name);}
    order.push_back(index.at(name));
  }
  const auto q = file["joint_pos"], dq = file["joint_vel"];
  const auto p = file["anchor_pos_w"], r = file["anchor_quat_xyzw"];
  for (const auto & column : {q, dq, p, r}) {
    if (!column.IsSequence() || column.size() != count) {
      throw std::invalid_argument("Motion length mismatch");
    }
  }
  frames_.reserve(count);
  for (size_t i = 0; i < count; ++i) {
    const auto pos = q[i].as<std::vector<float>>();
    const auto vel = dq[i].as<std::vector<float>>();
    if (pos.size() != n || vel.size() != n) {throw std::invalid_argument("Motion frame width");}
    auto & frame = frames_.emplace_back(n);
    for (size_t j = 0; j < n; ++j) {
      frame.joint_pos[j] = pos[order[j]];
      frame.joint_vel[j] = vel[order[j]];
    }
    auto xyz = p[i].as<std::array<float, 3>>();
    frame.pos = Eigen::Map<const Vec3>(xyz.data());
    if (!frame.joint_pos.allFinite() || !frame.joint_vel.allFinite() || !frame.pos.allFinite() ||
      !quat_from_xyzw(r[i].as<std::array<double, 4>>(), frame.quat))
    {
      throw std::invalid_argument("Invalid motion frame " + std::to_string(i));
    }
  }
}

void OfflineTrajectoryPlayer::reset(const Vec3 & position, const Quat & rotation)
{
  cursor_ = 0;
  rotation_ = yaw_quat(rotation) * yaw_quat(frames_.front().quat).conjugate();
  translation_ = position - rotation_ * frames_.front().pos;
}
void OfflineTrajectoryPlayer::advance(double dt_s)
{
  if (!std::isfinite(dt_s) || dt_s < 0) {throw std::invalid_argument("Invalid time step");}
  cursor_ = std::min(cursor_ + dt_s, end_);
}
void OfflineTrajectoryPlayer::sample(double offset_s, TrajectorySample & out) const
{
  if (!std::isfinite(offset_s) || offset_s < 0) {throw std::invalid_argument("Invalid lookahead");}
  const double time = std::clamp(cursor_ + offset_s, 0.0, end_);
  const size_t last = frames_.size() - 1;
  const double frame = time == end_ ? static_cast<double>(last) : time / dt_;
  const size_t i = static_cast<size_t>(frame);
  const auto & a = frames_[i];
  const auto & b = frames_[std::min(i + 1, last)];
  const float t = frame - i;
  out.joint_pos = (1 - t) * a.joint_pos + t * b.joint_pos;
  out.joint_vel = (1 - t) * a.joint_vel + t * b.joint_vel;
  out.pos = translation_ + rotation_ * ((1 - t) * a.pos + t * b.pos);
  out.quat = rotation_ * a.quat.slerp(t, b.quat);
}
}
