#pragma once
#include <sys/types.h>
#include <chrono>
#include <vector>
#include "legged_mujoco_sim/core/physics_engine.hpp"

namespace legged::sim
{
// A private, request-driven link to the native Studio process. No rendering on the physics loop.
class Studio
{
public:
  Studio(const mjModel * model, bool has_scan, bool show_scan);
  ~Studio();
  Studio(const Studio &) = delete;
  Studio & operator=(const Studio &) = delete;
  bool synchronize(PhysicsEngine & physics, mjvPerturb & drag);
  std::vector<Vector3> * height_hits() {return show_scan_ ? &hits_ : nullptr;}

private:
  int fd_{-1};
  pid_t pid_{-1};
  std::vector<double> state_;
  std::vector<Vector3> hits_;
  uint64_t generation_{0};
  bool show_scan_{false};
  std::chrono::steady_clock::time_point deadline_{};
};
}  // namespace legged::sim
