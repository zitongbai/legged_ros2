#pragma once
#include <sys/types.h>
#include <chrono>
#include <vector>
#include "legged_mujoco_sim/core/physics_engine.hpp"
#include "legged_mujoco_sim/studio/protocol.hpp"

namespace legged::sim
{
// Private frame-driven socket. Neither the renderer nor ROS advances physics.
class Studio
{
public:
  Studio(const mjModel * model, bool has_scan, bool show_scan);
  ~Studio();
  Studio(const Studio &) = delete;
  Studio & operator=(const Studio &) = delete;
  bool synchronize(PhysicsEngine & physics);
  std::vector<Vector3> * height_hits() {return show_scan_ ? &hits_ : nullptr;}
  wire::Request input;
  wire::Reply reply;
  uint64_t release_id{};
  bool new_frame{};

private:
  void apply(PhysicsEngine & physics, const wire::Request & request);
  int fd_{-1};
  pid_t pid_{-1};
  std::vector<double> state_;
  std::vector<Vector3> hits_;
  uint64_t generation_{0};
  bool show_scan_{false};
  wire::Request pending_;
  std::chrono::steady_clock::time_point deadline_{};
};
}  // namespace legged::sim
