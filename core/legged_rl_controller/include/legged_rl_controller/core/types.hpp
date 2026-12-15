#pragma once
#include <Eigen/Geometry>
#include <cstdint>
#include <vector>
#include <string>

namespace legged::core
{


struct RobotState
{
  Eigen::VectorXf joint_pos;
  Eigen::VectorXf joint_vel;
  Eigen::Vector3f root_ang_vel_b{Eigen::Vector3f::Zero()};
  Eigen::Quaternionf root_quat{Eigen::Quaternionf::Identity()};
  bool valid = false;
};
struct ExternalInput
{

  bool has_velocity_cmd = false;
  double velocity_cmd_age_s = -1.0;
  Eigen::Vector3f velocity_cmd{Eigen::Vector3f::Zero()};

  bool has_height_scan = false;
  double height_scan_age_s = -1.0;
  uint64_t height_scan_seq = 0;
  const float * height_scan_data = nullptr;
  size_t height_scan_size = 0;

  bool has_odom = false;
  double odom_age_s = -1.0;
  Eigen::Vector3f root_pos_w{Eigen::Vector3f::Zero()};
  Eigen::Quaternionf root_quat_w{Eigen::Quaternionf::Identity()};
  Eigen::Vector3f root_lin_vel_b{Eigen::Vector3f::Zero()};

  bool has_goal = false;
  Eigen::Vector3f goal_pos_w{Eigen::Vector3f::Zero()};
  Eigen::Quaternionf goal_quat_w{Eigen::Quaternionf::Identity()};

  bool has_anchor_pose = false;
  double anchor_pose_age_s = -1.0;
  Eigen::Vector3f anchor_pos_w{Eigen::Vector3f::Zero()};
  Eigen::Quaternionf anchor_quat_w{Eigen::Quaternionf::Identity()};
};
struct PolicyOutput
{
  Eigen::VectorXf joint_pos_target;
  Eigen::VectorXf joint_kp;
  Eigen::VectorXf joint_kd;
  bool safety_triggered = false;
  std::string safety_reason;
  float inference_time_ms = 0.0f;
  bool perception_gate = false;
};

struct TrajectorySample
{
  Eigen::VectorXf joint_pos, joint_vel;
  Eigen::Vector3f pos;
  Eigen::Quaternionf quat;
  explicit TrajectorySample(size_t n)
  : joint_pos(n), joint_vel(n) {}
};
using Tensors = std::vector<std::vector<float>>;
}
