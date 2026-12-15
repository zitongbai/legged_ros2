#pragma once

#include <mujoco/mujoco.h>
#include <memory>
#include "legged_mujoco_sim/core/types.hpp"

namespace legged::sim
{
struct LidarConfig
{
  std::string pattern{"mid360"};
  int points_per_second{200000}, rate{10}, slices{20}, lines{4};
  double min_range{0.1}, max_range{40.0};
};

struct Point
{
  float x, y, z;
  uint16_t ring;
  int64_t offset_ns;
};

struct Cloud
{
  int64_t stamp_ns{0};
  std::vector<Point> points;
};

// Single producer. The ray worker owns its mjData and never reads the live state.
class Lidar
{
public:
  Lidar(const mjModel * model, const LidarConfig & cfg, const std::string & calibration);
  ~Lidar();
  ImuData capture(const mjData * data, int64_t stamp_ns, bool held);
  bool take(Cloud & cloud);
  void reset();

private:
  struct Worker;
  std::unique_ptr<Worker> worker_;
};
}  // namespace legged::sim
