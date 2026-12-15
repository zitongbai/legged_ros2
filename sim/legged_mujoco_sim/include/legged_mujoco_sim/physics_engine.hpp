#pragma once
#include <mujoco/mujoco.h>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "legged_msgs/msg/sim_low_cmd.hpp"
#include "legged_msgs/msg/sim_low_state.hpp"
#include "legged_mujoco_sim/sim_config.hpp"

namespace legged::sim
{
using State = legged_msgs::msg::SimLowState;
using Command = legged_msgs::msg::SimLowCmd;
using Pose = geometry_msgs::msg::PoseStamped;
using Data = std::unique_ptr<mjData, decltype(&mj_deleteData)>;

class PhysicsEngine
{
public:
  explicit PhysicsEngine(const SimConfig & cfg);
  void reset();
  bool command(const Command & msg, int64_t now);
  void step(int64_t now, const mjvPerturb * perturb = nullptr);
  void observe(State & state, Pose & pose);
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
  int root_, key_, band_id_;
  std::vector<Motor> motors_;
  std::vector<Imu> imus_;
  std::vector<size_t> indices_;
  Command cmd_;
  int64_t stamp_{0};
};
}  // namespace legged::sim
