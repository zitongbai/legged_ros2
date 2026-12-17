#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace legged::sim::wire
{
// Private native IPC between two processes built for the same host.
constexpr std::size_t kMaxHits = 1500, kMaxControllers = 16;
constexpr char kDirections[] = "wsadqe";
struct Pose
{
  double x{}, y{}, yaw{};
};
struct Request
{
  int hold{-1};
  bool reset{}, band{}, show_scan{}, place{}, prepare{}, goal{}, stop{};
  char binding{};
  uint8_t directions{};
  int linear{}, angular{};
  Pose pose;
};

struct Controller
{
  char binding{}, name[64]{}, state[24]{};
};
struct Status
{
  uint64_t released{};
  int count{}, linear{}, angular{}, gears{};
  double speed{}, turn{};
  Controller controllers[kMaxControllers]{};
  char message[160]{}, mode[16]{};
  Pose pose;
};
struct Reply
{
  bool held{}, band{}, teleop{}, pending{};
  char notice[96]{};
  Status status;
};
// Reply is followed by mjSTATE_INTEGRATION and zero or more XYZ triples.
}  // namespace legged::sim::wire
