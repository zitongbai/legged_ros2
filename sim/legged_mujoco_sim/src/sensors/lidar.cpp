#include "legged_mujoco_sim/sensors/lidar.hpp"

#include <cmath>
#include <condition_variable>
#include <mutex>
#include <stdexcept>
#include <thread>
#include "yaml-cpp/yaml.h"

namespace legged::sim
{
namespace
{
struct Transform
{
  Vector3 p{};
  Quaternion q{};
};

Transform extrinsic(const YAML::Node & cfg)
{
  Transform t;
  t.p = cfg["xyz"].as<Vector3>();
  const auto rpy = cfg["rpy"].as<Vector3>();
  for (int i = 0; i < 3; ++i) {
    if (!std::isfinite(t.p[i]) || !std::isfinite(rpy[i])) {
      throw std::invalid_argument("Nonfinite lidar transform");
    }
  }
  // Fixed-axis roll, pitch, yaw, matching URDF.
  mju_euler2Quat(t.q.data(), rpy.data(), "XYZ");
  return t;
}

Transform compose(const mjtNum * p, const mjtNum * q, const Transform & t)
{
  Transform out;
  mju_mulPose(out.p.data(), out.q.data(), p, q, t.p.data(), t.q.data());
  return out;
}

struct Slice
{
  int64_t stamp{0};
  uint64_t generation{0}, index{0};
  Transform origin;
  std::vector<mjtNum> state;
};

Vector3 direction(const LidarConfig & cfg, int i, int count)
{
  constexpr double turn = 2 * mjPI;
  double azimuth, elevation;
  if (cfg.pattern == "mid360") {
    // Synthetic rosette, not the proprietary firing sequence. -7 to +52 degrees.
    azimuth = turn * 10 * i / count;
    elevation = (22.5 + 29.5 * std::sin(azimuth * 41.381966)) * mjPI / 180;
  } else {
    azimuth = turn * (i / cfg.lines) / (count / cfg.lines);
    elevation = cfg.lines == 1 ? 0 :
      (-15.0 + 30.0 * (i % cfg.lines) / (cfg.lines - 1)) * mjPI / 180;
  }
  return {std::cos(azimuth) * std::cos(elevation), std::sin(azimuth) * std::cos(elevation),
    std::sin(elevation)};
}
}

struct Lidar::Worker
{
  const mjModel * model;
  const LidarConfig cfg;
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data;
  int mount, rays;
  Transform imu, cloud;
  double acc_scale;
  std::vector<Vector3> pattern;
  std::vector<mjtNum> world, local, ranges;
  std::vector<int> ids;
  static constexpr unsigned int fields = mjSTATE_QPOS | mjSTATE_MOCAP_POS | mjSTATE_MOCAP_QUAT;
  std::mutex mutex;
  std::condition_variable wake;
  std::array<Slice, 8> queue;
  size_t head{0}, pending{0};
  uint64_t generation{0}, sequence{0};
  Cloud ready;
  bool stop{false};
  std::thread thread;

  Worker(const mjModel * m, const LidarConfig & c, const std::string & file)
  : model(m), cfg(c), data(mj_makeData(m), mj_deleteData)
  {
    if (!data) {throw std::runtime_error("Cannot allocate ray worker");}
    if ((c.pattern != "mid360" && c.pattern != "spinning") ||
      c.rate < 1 || c.rate > 200 || c.slices < 2 || c.slices > 1000 ||
      c.lines < 1 || c.lines > 128 || c.points_per_second <= 0 ||
      c.points_per_second > 2000000 || c.points_per_second % (c.rate * c.slices) ||
      !(c.max_range > c.min_range && c.min_range >= 0 && std::isfinite(c.max_range)))
    {
      throw std::invalid_argument("Invalid lidar pattern, sampling rate or range");
    }
    const int count = c.points_per_second / c.rate;
    if (count % c.lines) {throw std::invalid_argument("Incomplete lidar rings");}
    rays = count / c.slices;
    const auto calibration = YAML::LoadFile(file);
    mount = mj_name2id(model, mjOBJ_BODY, calibration["mount_frame"].as<std::string>().c_str());
    if (mount < 0) {throw std::invalid_argument("Unknown lidar mount_frame");}
    imu = extrinsic(calibration["mount_to_lidar_imu"]);
    cloud = extrinsic(calibration["lidar_imu_to_cloud"]);
    const std::string unit = calibration["lidar_acc_unit"].as<std::string>();
    if (unit != "g" && unit != "m_s2") {throw std::invalid_argument("Invalid lidar_acc_unit");}
    acc_scale = unit == "g" ? 1.0 / 9.80665 : 1.0;
    for (int i = 0; i < count; ++i) {pattern.push_back(direction(c, i, count));}
    world.resize(3 * rays);
    local.resize(3 * rays);
    ids.resize(rays);
    ranges.resize(rays);
    for (auto & slot : queue) {slot.state.resize(mj_stateSize(model, fields));}
    ready.points.reserve(count);
    thread = std::thread(&Worker::run, this);
  }

  ~Worker()
  {
    {
      std::lock_guard<std::mutex> lock(mutex);
      stop = true;
    }
    wake.notify_one();
    thread.join();
  }

  ImuData measure(const mjData * d, const Transform & frame, bool held) const
  {
    ImuData out;
    out.orientation = frame.q;
    mjtNum inv[4], force[3];
    mju_negQuat(inv, frame.q.data());
    if (held) {
      mju_scl3(force, model->opt.gravity, -1);
    } else {
      // mj_forward with accelerometer sensors includes post-constraint forces.
      // XBODY is the link origin. Its acceleration already includes -gravity.
      mjtNum v[6], a[6], arm[3], tangent[3], centripetal[3];
      mj_objectVelocity(model, d, mjOBJ_XBODY, mount, v, 0);
      mj_objectAcceleration(model, d, mjOBJ_XBODY, mount, a, 0);
      mju_rotVecQuat(out.angular_velocity.data(), v, inv);
      mju_sub3(arm, frame.p.data(), d->xpos + 3 * mount);
      mju_cross(tangent, a, arm);
      mju_cross(centripetal, v, arm);
      mjtNum radial[3];
      mju_cross(radial, v, centripetal);
      mju_add3(force, a + 3, tangent);
      mju_addTo3(force, radial);
    }
    mju_rotVecQuat(out.linear_acceleration.data(), force, inv);
    mju_scl3(out.linear_acceleration.data(), out.linear_acceleration.data(), acc_scale);
    return out;
  }

  void trace(const Slice & slot, Cloud & frame)
  {
    mj_setState(model, data.get(), slot.state.data(), fields);
    mj_fwdPosition(model, data.get());
    const int start = (slot.index % cfg.slices) * rays;
    const double phase = cfg.pattern == "mid360" ?
      std::fmod((slot.index / cfg.slices) * 2.399963229728653, 2 * mjPI) : 0;
    const double c = std::cos(phase), s = std::sin(phase);
    for (int i = 0; i < rays; ++i) {
      const auto & u = pattern[start + i];
      auto * dir = local.data() + 3 * i;
      dir[0] = c * u[0] - s * u[1];
      dir[1] = s * u[0] + c * u[1];
      dir[2] = u[2];
      mju_rotVecQuat(world.data() + 3 * i, dir, slot.origin.q.data());
    }
    constexpr mjtByte environment[mjNGROUP] = {1};
    mj_multiRay(
      model, data.get(), slot.origin.p.data(), world.data(), environment, 1, -1,
      ids.data(), ranges.data(), nullptr, rays, cfg.max_range);
    for (int i = 0; i < rays; ++i) {
      const double r = ranges[i];
      if (!(r >= cfg.min_range && r <= cfg.max_range)) {continue;}
      const auto * dir = local.data() + 3 * i;
      frame.points.push_back(
        {
          static_cast<float>(r * dir[0]), static_cast<float>(r * dir[1]),
          static_cast<float>(r * dir[2]), static_cast<uint16_t>((start + i) % cfg.lines),
          slot.stamp - frame.stamp_ns});
    }
  }

  void run()
  {
    Slice slot;
    slot.state.resize(mj_stateSize(model, fields));
    Cloud frame;
    frame.points.reserve(pattern.size());
    uint64_t expected = 0, epoch = 0;
    int64_t previous = 0;
    for (;; ) {
      {
        std::unique_lock<std::mutex> lock(mutex);
        wake.wait(lock, [&] {return stop || pending;});
        if (stop) {return;}
        std::swap(slot, queue[head]);
        head = (head + 1) % queue.size();
        --pending;
      }
      // Discard partial scans across a reset, queue overrun or time discontinuity.
      const int part = slot.index % cfg.slices;
      if (!part) {
        frame.stamp_ns = slot.stamp;
        frame.points.clear();
        expected = slot.index;
        epoch = slot.generation;
      }
      if (slot.index != expected || epoch != slot.generation ||
        (part && slot.stamp <= previous)) {continue;}
      previous = slot.stamp;
      ++expected;
      trace(slot, frame);
      if (part + 1 == cfg.slices && !frame.points.empty() && frame.points.back().offset_ns > 0) {
        std::lock_guard<std::mutex> lock(mutex);
        if (generation == epoch) {std::swap(ready, frame);}
      }
    }
  }
};

Lidar::Lidar(const mjModel * model, const LidarConfig & cfg, const std::string & calibration)
: worker_(std::make_unique<Worker>(model, cfg, calibration)) {}
Lidar::~Lidar() = default;

ImuData Lidar::capture(const mjData * d, int64_t stamp_ns, bool held)
{
  auto & w = *worker_;
  const auto sensor = compose(d->xpos + 3 * w.mount, d->xquat + 4 * w.mount, w.imu);
  const auto index = w.sequence++;
  {
    std::lock_guard<std::mutex> lock(w.mutex);
    if (w.pending < w.queue.size()) {
      auto & slot = w.queue[(w.head + w.pending) % w.queue.size()];
      ++w.pending;
      slot.index = index;
      slot.generation = w.generation;
      slot.stamp = stamp_ns;
      slot.origin = compose(sensor.p.data(), sensor.q.data(), w.cloud);
      mj_getState(w.model, d, slot.state.data(), Worker::fields);
    }
  }
  w.wake.notify_one();
  return w.measure(d, sensor, held);
}

bool Lidar::take(Cloud & cloud)
{
  auto & w = *worker_;
  std::lock_guard<std::mutex> lock(w.mutex);
  if (w.ready.points.empty()) {return false;}
  cloud.points.clear();
  std::swap(cloud, w.ready);
  return true;
}

void Lidar::reset()
{
  auto & w = *worker_;
  std::lock_guard<std::mutex> lock(w.mutex);
  ++w.generation;
  w.pending = w.sequence = 0;
  w.ready.points.clear();
}
}  // namespace legged::sim
