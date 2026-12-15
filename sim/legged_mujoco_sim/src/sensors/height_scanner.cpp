#include "legged_mujoco_sim/sensors/height_scanner.hpp"

#include <cmath>
#include <stdexcept>
#include "yaml-cpp/yaml.h"

namespace legged::sim
{
HeightScanner::HeightScanner(const std::string & elevation_config)
{
  auto cfg = YAML::LoadFile(elevation_config)["legged_elevation"]["ros__parameters"];
  auto & g = grid_;
  g.frame = cfg["frame_id"].as<std::string>();
  g.resolution = cfg["resolution"].as<double>();
  auto offset = cfg["center_offset_xy"].as<std::array<double, 2>>();
  auto size = cfg["size_xy"].as<std::array<double, 2>>();
  g.offset_x = offset[0];
  g.offset_y = offset[1];
  if (cfg["alignment"].as<std::string>() != "yaw" || g.frame.empty() ||
    !std::isfinite(g.offset_x) || !std::isfinite(g.offset_y) || !(g.resolution > 0))
  {
    throw std::invalid_argument("Invalid yaw-aligned elevation grid");
  }
  auto count = [&](double length) {
      const double n = length / g.resolution;
      if (!(n >= 1 && n <= 2047 && std::abs(n - std::round(n)) < 1e-6)) {
        throw std::invalid_argument("Grid lengths must be positive multiples of resolution");
      }
      return 1 + static_cast<int>(std::round(n));
    };
  g.nx = count(size[0]);
  g.ny = count(size[1]);
}

bool HeightScanner::scan(
  const mjModel * model, const mjData * data, const BodyState & anchor,
  std::vector<float> & heights, std::vector<Vector3> * hits) const
{
  const auto & g = grid_;
  heights.resize(g.nx * g.ny);
  if (hits) {hits->resize(heights.size());}
  const auto & q = anchor.orientation;
  const auto & p = anchor.position;
  const double yaw = std::atan2(
    2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
  const double c = std::cos(yaw), s = std::sin(yaw);
  constexpr mjtByte environment[mjNGROUP] = {1};
  constexpr mjtNum down[] = {0, 0, -1};
  constexpr double above = 20;
  for (int j = 0; j < g.ny; ++j) {
    const double y = g.offset_y + (j - 0.5 * (g.ny - 1)) * g.resolution;
    for (int i = 0; i < g.nx; ++i) {
      const double x = g.offset_x + (i - 0.5 * (g.nx - 1)) * g.resolution;
      const mjtNum start[] = {p[0] + c * x - s * y, p[1] + s * x + c * y, p[2] + above};
      int id;
      const double distance = mj_ray(model, data, start, down, environment, 1, -1, &id, nullptr);
      if (distance < 0 || !std::isfinite(distance)) {return false;}
      const int index = j * g.nx + i;
      heights[index] = static_cast<float>(distance - above);
      if (hits) {(*hits)[index] = {start[0], start[1], start[2] - distance};}
    }
  }
  return true;
}
}  // namespace legged::sim
