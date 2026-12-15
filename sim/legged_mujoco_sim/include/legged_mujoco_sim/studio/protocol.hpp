#pragma once

#include <array>
#include <cstddef>

namespace legged::sim::wire
{
// Request: hold/reset/band, 16 mouse constraint fields, then the height overlay flag.
constexpr std::size_t kHeightFlag = 19;
using Request = std::array<double, kHeightFlag + 1>;

// Reply: held, band, mjSTATE_INTEGRATION, then zero or more world XYZ triples.
// Bound the socket packet and leave space for the robot in Studio's 2000-geom scene.
constexpr std::size_t kMaxHits = 1500;
}  // namespace legged::sim::wire
