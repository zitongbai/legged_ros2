#pragma once
#include "legged_mujoco_sim/sensors/lidar.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "legged_msgs/msg/sim_low_cmd.hpp"
#include "legged_msgs/msg/sim_low_state.hpp"
#include "legged_mujoco_sim/core/config.hpp"
#include "legged_mujoco_sim/core/types.hpp"

namespace legged::sim
{
using Points = sensor_msgs::msg::PointCloud2;
using LowCmd = legged_msgs::msg::SimLowCmd;
using LowState = legged_msgs::msg::SimLowState;
using Pose = geometry_msgs::msg::PoseStamped;
using Imu = sensor_msgs::msg::Imu;

void convert(const Cloud & frame, Points & msg);
void convert(const LowCmd & msg, Command & cmd);
void convert(const BodyState & body, geometry_msgs::msg::Pose & pose);
void convert(const BodyState & body, nav_msgs::msg::Odometry & odom);
void convert(const ImuData & data, Imu & imu);
void convert(const State & state, const SimConfig & cfg, LowState & msg);
}  // namespace legged::sim
