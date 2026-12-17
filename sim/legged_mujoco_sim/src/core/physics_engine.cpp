#include "legged_mujoco_sim/core/physics_engine.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <unordered_set>

namespace legged::sim
{
namespace
{
mjModel * load(const SimConfig & cfg)
{
  namespace fs = std::filesystem;
  if (mj_version() != mjVERSION_HEADER || mjVERSION_HEADER / 1000000 != 4) {
    throw std::runtime_error("Expected matching MuJoCo 4 headers and runtime");
  }
  char error[2048]{};
  mjModel * model = nullptr;
  if (cfg.arena.empty()) {
    model = mj_loadXML(cfg.model.c_str(), nullptr, error, sizeof(error));
  } else {
    // Anchor the virtual scene beside the robot so compiler meshdir stays relative to it.
    const fs::path robot = cfg.model;
    const auto path = (robot.parent_path() / "__legged_scene.xml").string();
    if ((cfg.arena + cfg.model).find_first_of("&<\"") != std::string::npos) {
      throw std::invalid_argument("Unsupported character in MJCF include path");
    }
    const auto xml = "<mujoco><include file=\"" + robot.filename().string() +
      "\"/><include file=\"" + cfg.arena + "\"/></mujoco>";
    mjVFS files;
    mj_defaultVFS(&files);
    if (mj_addBufferVFS(&files, path.c_str(), xml.data(), xml.size()) == 0) {
      model = mj_loadXML(path.c_str(), &files, error, sizeof(error));
    }
    mj_deleteVFS(&files);
  }
  if (!model) {
    throw std::runtime_error(
            std::string("MJCF load failed (check scripts/setup/mujoco_models.py): ") + error);
  }
  return model;
}

int id(const mjModel * m, mjtObj type, const std::string & name)
{
  const int value = mj_name2id(m, type, name.c_str());
  if (value < 0) {throw std::invalid_argument("Missing MJCF object: " + name);}
  return value;
}

void body(const mjModel * model, const mjData * data, int index, BodyState & out)
{
  mju_copy3(out.position.data(), data->xpos + 3 * index);
  mju_copy4(out.orientation.data(), data->xquat + 4 * index);
  mjtNum velocity[6];
  mj_objectVelocity(model, data, mjOBJ_XBODY, index, velocity, 1);
  mju_copy3(out.angular_velocity.data(), velocity);
  mju_copy3(out.linear_velocity.data(), velocity + 3);
}
}

PhysicsEngine::PhysicsEngine(const SimConfig & cfg)
: cfg_(cfg), model_(load(cfg), mj_deleteModel)
{
  auto * m = model_.get();
  m->opt.timestep = cfg.dt;
  if (cfg.speculative) {m->opt.enableflags |= mjENBL_SPECULATIVE;}
  root_ = id(m, mjOBJ_BODY, cfg.root);
  anchor_ = id(m, mjOBJ_BODY, cfg.anchor);
  key_ = cfg.keyframe.empty() ? -1 : id(m, mjOBJ_KEY, cfg.keyframe);
  band_id_ = cfg.band_body.empty() ? -1 : id(m, mjOBJ_BODY, cfg.band_body);
  std::unordered_set<std::string> names;
  for (const auto & name : cfg.joints) {
    const int j = id(m, mjOBJ_JOINT, name);
    if (!names.insert(name).second ||
      (m->jnt_type[j] != mjJNT_HINGE && m->jnt_type[j] != mjJNT_SLIDE))
    {
      throw std::invalid_argument("Expected a unique scalar joint: " + name);
    }
    int a = -1;
    for (int i = 0; i < m->nu; ++i) {
      if (m->actuator_trntype[i] == mjTRN_JOINT && m->actuator_trnid[2 * i] == j) {
        if (a != -1) {throw std::invalid_argument("Ambiguous motor: " + name);}
        a = i;
      }
    }
    if (a < 0 || m->actuator_gear[6 * a] != 1 || m->actuator_dyntype[a] != mjDYN_NONE ||
      m->actuator_gaintype[a] != mjGAIN_FIXED || m->actuator_gainprm[a * mjNGAIN] != 1 ||
      m->actuator_biastype[a] != mjBIAS_NONE)
    {
      throw std::invalid_argument("Expected direct-drive torque motor: " + name);
    }
    double lo = -INFINITY, hi = INFINITY;
    auto limit = [&](const mjtNum * range) {
        lo = std::max(lo, range[0]);
        hi = std::min(hi, range[1]);
      };
    if (m->actuator_ctrllimited[a]) {limit(m->actuator_ctrlrange + 2 * a);}
    if (m->actuator_forcelimited[a]) {limit(m->actuator_forcerange + 2 * a);}
    if (m->jnt_actfrclimited[j]) {limit(m->jnt_actfrcrange + 2 * j);}
    if (!std::isfinite(lo) || !std::isfinite(hi) || lo >= 0 || hi <= 0) {
      throw std::invalid_argument("Missing or invalid torque bounds: " + name);
    }
    motors_.push_back({m->jnt_qposadr[j], m->jnt_dofadr[j], a, lo, hi});
  }
  if (motors_.size() != static_cast<size_t>(m->nu)) {
    throw std::invalid_argument("Every actuator must be bound to a configured joint");
  }
  for (const auto & imu : cfg.imus) {
    if (imu.name.empty() || imu.frame.empty() || !names.insert(imu.name).second) {
      throw std::invalid_argument("Invalid IMU name or frame");
    }
    int site = -1;
    auto sensor = [&](const std::string & name, mjtSensor type) {
        const auto i = id(m, mjOBJ_SENSOR, name);
        if (m->sensor_type[i] != type || m->sensor_objtype[i] != mjOBJ_SITE ||
          (type == mjSENS_FRAMEQUAT && m->sensor_refid[i] != -1) ||
          (site >= 0 && m->sensor_objid[i] != site))
        {
          throw std::invalid_argument("IMU needs world orientation and one shared site: " + name);
        }
        site = m->sensor_objid[i];
        return m->sensor_adr[i];
      };
    imus_.push_back(
      {
        sensor(imu.quat, mjSENS_FRAMEQUAT), sensor(imu.gyro, mjSENS_GYRO),
        sensor(imu.acc, mjSENS_ACCELEROMETER)});
  }
  data_.reset(mj_makeData(m));
  if (!data_) {throw std::runtime_error("Cannot allocate MuJoCo state");}
  reset();
}

void PhysicsEngine::reset()
{
  ++generation_;
  held = true;
  band = cfg_.band;
  stamp_ = 0;
  if (key_ < 0) {mj_resetData(model(), data_.get());} else {
    mj_resetDataKeyframe(model(), data_.get(), key_);
  }
  mju_zero(data_->ctrl, model_->nu);
  mj_forward(model(), data_.get());
}

bool PhysicsEngine::place(double x, double y, double yaw)
{
  const auto * m = model();
  const int joint = m->body_jntadr[root_];
  if (joint < 0 || m->jnt_type[joint] != mjJNT_FREE ||
    !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) {return false;}

  // Stage a keyframe pose so a missed terrain ray never changes live state.
  Data next(mj_makeData(m), mj_deleteData);
  if (!next) {return false;}
  if (key_ >= 0) {mj_resetDataKeyframe(m, next.get(), key_);}
  auto * q = next->qpos + m->jnt_qposadr[joint];
  q[0] = x;
  q[1] = y;
  constexpr mjtNum up[] = {0, 0, 1}, down[] = {0, 0, -1};
  mju_axisAngle2Quat(q + 3, up, yaw);
  mju_zero(next->qvel, m->nv);
  mju_zero(next->ctrl, m->nu);
  mj_forward(m, next.get());

  // Robot contact spheres are in group 3, terrain in group 0. Keep the
  // configured posture and lift just enough for the highest supporting point.
  constexpr mjtByte terrain[mjNGROUP] = {1};
  double lift = -INFINITY;
  for (int i = 0; i < m->ngeom; ++i) {
    if (m->geom_group[i] != 3 || m->geom_type[i] != mjGEOM_SPHERE ||
      m->body_rootid[m->geom_bodyid[i]] != root_ ||
      !(m->geom_contype[i] || m->geom_conaffinity[i])) {continue;}
    const auto * center = next->geom_xpos + 3 * i;
    const mjtNum start[] = {center[0], center[1], q[2] + 20};
    int geom;
    const auto distance = mj_ray(m, next.get(), start, down, terrain, 1, -1, &geom, nullptr);
    if (distance >= 0) {
      lift = std::max(lift, start[2] - distance - center[2] + m->geom_size[3 * i]);
    }
  }
  if (!std::isfinite(lift)) {return false;}
  q[2] += lift + 0.002;
  mj_forward(m, next.get());
  data_.swap(next);
  ++generation_;
  held = true;
  band = cfg_.band;
  stamp_ = 0;
  return true;
}

bool PhysicsEngine::command(const Command & msg, int64_t now)
{
  stamp_ = 0;
  const auto n = motors_.size();
  const int64_t stamp = msg.stamp_ns;
  if (stamp <= 0 || stamp > now ||
    (now - stamp) * 1e-9 > cfg_.timeout || msg.joint_names.size() != n ||
    msg.position.size() != n || msg.velocity.size() != n || msg.effort.size() != n ||
    msg.kp.size() != n || msg.kd.size() != n)
  {
    return false;
  }
  for (size_t i = 0; i < n; ++i) {
    if (!std::isfinite(msg.position[i]) || !std::isfinite(msg.velocity[i]) ||
      !std::isfinite(msg.effort[i]) || !std::isfinite(msg.kp[i]) || !std::isfinite(msg.kd[i]) ||
      msg.kp[i] < 0 || msg.kd[i] < 0) {return false;}
  }
  if (indices_.empty()) {
    for (const auto & name : cfg_.joints) {
      const auto it = std::find(msg.joint_names.begin(), msg.joint_names.end(), name);
      if (it == msg.joint_names.end()) {
        indices_.clear();
        return false;
      }
      indices_.push_back(it - msg.joint_names.begin());
    }
  } else if (msg.joint_names != cmd_.joint_names) {
    return false;
  }
  cmd_ = msg;
  stamp_ = stamp;
  return true;
}

void PhysicsEngine::step(int64_t now, const mjvPerturb * perturb)
{
  auto * d = data_.get();
  if (held) {return;}
  bool fresh = stamp_ > 0 && now >= stamp_ && (now - stamp_) * 1e-9 <= cfg_.timeout;
  for (size_t i = 0; i < motors_.size(); ++i) {
    const auto & motor = motors_[i];
    double tau = 0;
    if (fresh) {
      const auto k = indices_[i];
      tau = cmd_.kp[k] * (cmd_.position[k] - d->qpos[motor.q]) +
        cmd_.kd[k] * (cmd_.velocity[k] - d->qvel[motor.v]) + cmd_.effort[k];
      if (!std::isfinite(tau)) {fresh = false;}
    }
    d->ctrl[motor.actuator] = std::clamp(tau, motor.lower, motor.upper);
  }
  if (!fresh) {
    stamp_ = 0;
    mju_zero(d->ctrl, model_->nu);
  }
  mju_zero(d->xfrc_applied, model_->nbody * 6);
  if (perturb && perturb->active) {mjv_applyPerturbForce(model(), d, perturb);}
  if (band && has_band()) {
    mjtNum v[6];
    mj_objectVelocity(model(), d, mjOBJ_BODY, band_id_, v, 0);
    const double dz = cfg_.height - d->xpos[3 * band_id_ + 2];
    d->xfrc_applied[6 * band_id_ + 2] += std::max(0.0, cfg_.stiffness * dz - cfg_.damping * v[5]);
  }
  mj_step(model(), d);
}

void PhysicsEngine::observe(State & s)
{
  // mj_step integrates qpos after computing sensors. Sample everything at the same time.
  auto * d = data_.get();
  mj_forward(model(), d);
  s.position.resize(motors_.size());
  s.velocity.resize(motors_.size());
  s.effort.resize(motors_.size());
  s.imus.resize(imus_.size());
  for (size_t i = 0; i < motors_.size(); ++i) {
    const auto & motor = motors_[i];
    s.position[i] = d->qpos[motor.q];
    s.velocity[i] = d->qvel[motor.v];
    s.effort[i] = d->qfrc_actuator[motor.v];
  }
  for (size_t i = 0; i < imus_.size(); ++i) {
    const auto & a = imus_[i];
    auto & imu = s.imus[i];
    mju_copy4(imu.orientation.data(), d->sensordata + a.quat);
    mju_copy3(imu.angular_velocity.data(), d->sensordata + a.gyro);
    if (held) {
      // Suspended at rest measures specific force, not free fall.
      mjtNum inv[4];
      mju_negQuat(inv, imu.orientation.data());
      mju_rotVecQuat(imu.linear_acceleration.data(), model()->opt.gravity, inv);
      mju_scl3(imu.linear_acceleration.data(), imu.linear_acceleration.data(), -1);
      imu.angular_velocity.fill(0);
    } else {
      mju_copy3(imu.linear_acceleration.data(), d->sensordata + a.acc);
    }
  }
  body(model(), d, root_, s.root);
  body(model(), d, anchor_, s.anchor);
  if (held) {
    s.root.linear_velocity = s.root.angular_velocity = {};
    s.anchor.linear_velocity = s.anchor.angular_velocity = {};
  }
}
}  // namespace legged::sim
