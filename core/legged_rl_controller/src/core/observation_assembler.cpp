#include "legged_rl_controller/core/observation_assembler.hpp"
#include "legged_rl_controller/core/math_utils.hpp"
#include <algorithm>
#include <stdexcept>

namespace legged::core
{
ObservationAssembler::ObservationAssembler(const PolicySpec & spec)
: spec_(spec)
{
  for (const auto & group:spec.inputs) {
    inputs_.emplace_back(elements(group.shape));
    for (const auto & t:group.terms) {
      histories_.emplace_back(t.width, t.history);
      scratch_.resize(std::max(t.width, scratch_.size()));
    }
  }
}
void ObservationAssembler::gather(Term type, const ObservationContext & ctx, float * dst) const
{
  const auto & robot = ctx.robot;
  const auto & ext = ctx.ext;
  auto append = [&](const auto & v) {dst = std::copy_n(v.data(), v.size(), dst);};
  switch (type) {
    case Term::Angular: append(robot.root_ang_vel_b);break;
    case Term::Linear: append(ext.root_lin_vel_b);break;
    case Term::Gravity: append(projected_gravity_b(robot.root_quat));break;
    case Term::Orientation: append(yaw_free_rot_tan_norm(robot.root_quat));break;
    case Term::Position: append(robot.joint_pos);break;
    case Term::Speed: append(robot.joint_vel);break;
    case Term::Action: append(ctx.last_action);break;
    case Term::RelativePosition:
      for (size_t i = 0; i < spec_.joints.size(); ++i) {
        dst[i] = robot.joint_pos[i] - spec_.defaults[i];
      }
      break;
    case Term::Goal: {
        const auto inverse = yaw_quat(ext.anchor_quat_w).conjugate();
        const Vec3 delta = inverse * (ext.goal_pos_w - ext.anchor_pos_w);
        const float distance = std::hypot(delta.x(), delta.y());
        const float scale = distance > spec_.goal_distance ? spec_.goal_distance / distance : 1.f;
        const Vec3 heading = (inverse * yaw_quat(ext.goal_quat_w)) * Vec3::UnitX();
        dst[0] = delta.x() * scale;
        dst[1] = delta.y() * scale;
        dst[2] = heading.y();
        dst[3] = heading.x();
        break;
      }
    case Term::Velocity:
      for (size_t i = 0; i < 3; ++i) {
        auto range = spec_.ranges[i];
        const bool fresh = ext.has_velocity_cmd && ext.velocity_cmd_age_s >= 0 &&
          ext.velocity_cmd_age_s <= spec_.velocity_timeout;
        dst[i] = fresh ? std::clamp(ext.velocity_cmd[i], range[0], range[1]) : 0.0f;
      }
      break;
    case Term::Motion:
    case Term::AnchorPosition:
    case Term::AnchorOrientation:
      if (ctx.reference.size() != spec_.lookahead.size()) {
        throw std::logic_error("Reference window size");
      }
      for (const auto & sample:ctx.reference) {
        if (type == Term::Motion) {
          append(sample.joint_pos);
          append(sample.joint_vel);
        } else {
          const auto relative = subtract_frame_transforms(
            spec_.need_anchor ? ext.anchor_pos_w : ext.root_pos_w,
            spec_.need_anchor ? ext.anchor_quat_w : ext.root_quat_w, sample.pos, sample.quat);
          if (type == Term::AnchorPosition) {append(relative.first);} else {
            append(rot6d_first_two_cols(relative.second));
          }
        }
      }
      break;
  }
}
const Tensors & ObservationAssembler::assemble(const ObservationContext & ctx)
{
  size_t index = 0;
  for (size_t i = 0; i < spec_.inputs.size(); ++i) {
    const auto & group = spec_.inputs[i];
    auto dst = inputs_[i].data();
    if (group.kind == InputSpec::Kind::Gate) {*dst = ctx.gate ? 1.f : 0.f;continue;}
    if (group.kind == InputSpec::Kind::Height) {
      const auto & scan = spec_.scan;
      if (!ctx.ext.height_scan_data || ctx.ext.height_scan_size != inputs_[i].size()) {
        throw std::invalid_argument("Scan buffer mismatch");
      }
      for (size_t j = 0; j < inputs_[i].size(); ++j) {
        dst[j] = std::clamp(ctx.ext.height_scan_data[j] - scan.offset, scan.clip[0], scan.clip[1]);
      }
      continue;
    }
    const size_t first = index;
    for (const auto & term:group.terms) {
      auto & history = histories_[index++];
      gather(term.type, ctx, scratch_.data());
      for (size_t j = 0; j < term.width; ++j) {
        scratch_[j] = std::clamp(scratch_[j], term.clip[0], term.clip[1]) * term.scale[j];
      }
      if (first_) {history.reset(scratch_.data());} else {history.push(scratch_.data());}
      if (!group.frame_major) {
        history.copy_oldest_to_newest(dst);
        dst += term.width * term.history;
      }
    }
    if (group.frame_major) {
      for (size_t age = group.terms.front().history; age > 0; --age) {
        size_t h = first;
        for (const auto & term:group.terms) {
          histories_[h++].copy_frame(age - 1, dst);
          dst += term.width;
        }
      }
    }
  }
  first_ = false;
  return inputs_;
}
}
