#pragma once

#include <mujoco/mujoco.h>
#include <string>
#include <vector>
#include "legged_mujoco_sim/core/types.hpp"

namespace legged::sim
{
struct Grid
{
  std::string frame;
  double resolution, offset_x, offset_y;
  int nx, ny;
};

class HeightScanner
{
public:
  explicit HeightScanner(const std::string & elevation_config);
  const Grid & grid() const {return grid_;}
  // Closed XY grid, Y outermost. False means no complete measurement was available.
  bool scan(
    const mjModel * model, const mjData * data, const BodyState & anchor,
    std::vector<float> & heights, std::vector<Vector3> * hits = nullptr) const;

private:
  Grid grid_;
};
}  // namespace legged::sim
