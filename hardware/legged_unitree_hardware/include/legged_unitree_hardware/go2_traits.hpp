#pragma once
#include "legged_unitree_hardware/motor_crc.hpp"
#include "unitree_go/msg/low_state.hpp"
namespace legged::go2
{
enum class JointIndex
{
  FR_Hip = 0,
  FR_Thigh = 1,
  FR_Calf = 2,
  FL_Hip = 3,
  FL_Thigh = 4,
  FL_Calf = 5,
  RR_Hip = 6,
  RR_Thigh = 7,
  RR_Calf = 8,
  RL_Hip = 9,
  RL_Thigh = 10,
  RL_Calf = 11,
};

static const std::map<std::string, JointIndex> go2_joint_index_map = {
  {"FR_hip_joint", JointIndex::FR_Hip},
  {"FR_thigh_joint", JointIndex::FR_Thigh},
  {"FR_calf_joint", JointIndex::FR_Calf},
  {"FL_hip_joint", JointIndex::FL_Hip},
  {"FL_thigh_joint", JointIndex::FL_Thigh},
  {"FL_calf_joint", JointIndex::FL_Calf},
  {"RR_hip_joint", JointIndex::RR_Hip},
  {"RR_thigh_joint", JointIndex::RR_Thigh},
  {"RR_calf_joint", JointIndex::RR_Calf},
  {"RL_hip_joint", JointIndex::RL_Hip},
  {"RL_thigh_joint", JointIndex::RL_Thigh},
  {"RL_calf_joint", JointIndex::RL_Calf},
};


struct Traits
{
  using State = unitree_go::msg::LowState;
  using Command = unitree_go::msg::LowCmd;
  static constexpr auto node_name = "go2_lowlevel_node";
  static const auto & indices() {return go2_joint_index_map;}
  static void init(Command & cmd)
  {
    cmd.head = {0xFE, 0xEF};
    cmd.level_flag = 0xFF;
    for (auto & m : cmd.motor_cmd) {
      m.mode = 1; m.q = PosStopF; m.dq = VelStopF;
    }
  }
  static void sync(Command & cmd, const State & state) {(void)cmd; (void)state;}
  static void checksum(Command & cmd) {get_crc(cmd);}
};
}
