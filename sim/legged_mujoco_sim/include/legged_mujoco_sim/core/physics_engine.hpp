#pragma once
#include <mujoco/mujoco.h>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "legged_mujoco_sim/core/types.hpp"
#include "legged_mujoco_sim/core/config.hpp"

namespace legged::sim
{
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;

class PhysicsEngine
{
public:
  explicit PhysicsEngine(const SimConfig & cfg);
  void reset();
  bool place(double x, double y, double yaw);
  bool command(const Command & msg, int64_t now);
  void step(int64_t now, const mjvPerturb * perturb = nullptr);
  void observe(State & state);
  uint64_t generation() const {return generation_;}
  bool held{true}, band{false};
  const mjModel * model() const {return model_.get();}
  const mjData * data() const {return data_.get();}
  bool has_band() const {return band_id_ >= 0;}

private:
  struct Motor
  {
    int q, v, actuator;
    double lower, upper;
  };
  struct Imu
  {
    int quat, gyro, acc;
  };
  SimConfig cfg_;
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  Data data_{nullptr, mj_deleteData};
  uint64_t generation_{0};
  int root_, anchor_, key_, band_id_;
  std::vector<Motor> motors_;
  std::vector<Imu> imus_;
  std::vector<size_t> indices_;
  Command cmd_;
  int64_t stamp_{0};
};
}  // namespace legged::sim
