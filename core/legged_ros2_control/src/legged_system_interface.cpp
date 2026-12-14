/**
 * @file legged_system_interface.cpp
 * @author xiaobaige (zitongbai@outlook.com)
 * @brief
 * @version 0.1
 * @date 2025-07-15
 *
 * @copyright Copyright (c) 2025
 *
 */

#include <algorithm>
#include <cmath>
#include "legged_ros2_control/legged_system_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"


namespace legged
{

CallbackReturn LeggedSystemInterface::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  logger_ = std::make_shared<rclcpp::Logger>(
    rclcpp::get_logger(
      "controller_manager.resource_manager.hardware_component.system.LeggedSystemInterface"));

  auto parse = [](const std::string & text, double & value) {
      size_t used = 0;
      try {
        value = std::stod(text, &used);
      } catch (const std::exception &) {
        return false;
      }
      return used == text.size() && std::isfinite(value);
    };
  const auto & params = info.hardware_parameters;
  if (params.count("enable_lowlevel_write")) {
    auto value = params.at("enable_lowlevel_write");
    std::transform(value.begin(), value.end(), value.begin(), ::tolower);
    if (value != "true" && value != "false") {return CallbackReturn::ERROR;}
    enable_lowlevel_write_ = value == "true";
  }
  if (params.count("lowstate_timeout_s")) {
    if (!parse(params.at("lowstate_timeout_s"), lowstate_timeout_s_) || lowstate_timeout_s_ <= 0) {
      return CallbackReturn::ERROR;
    }
  }
  // Resize vectors based on the number of joints
  joint_data_.resize(info.joints.size());
  for (size_t i = 0; i < info.joints.size(); ++i) {
    joint_data_[i].name = info.joints[i].name;

    auto it = std::find_if(
      info.joints[i].command_interfaces.begin(),
      info.joints[i].command_interfaces.end(),
      [](const hardware_interface::InterfaceInfo & interface) {
        return interface.name == hardware_interface::HW_IF_EFFORT;
      });
    auto & limits = joint_data_[i].tau_range_;
    if (it == info.joints[i].command_interfaces.end() ||
      !parse(it->min, limits[0]) || !parse(it->max, limits[1]) ||
      limits[0] > 0 || limits[1] < 0 || limits[0] == limits[1])
    {
      RCLCPP_ERROR(*logger_, "Invalid effort limits for %s", joint_data_[i].name.c_str());
      return CallbackReturn::ERROR;
    }

    RCLCPP_INFO(*logger_, "Joint %zu: %s", i, joint_data_[i].name.c_str());
  }

  imu_data_.resize(info.sensors.size());
  for (size_t i = 0; i < info.sensors.size(); i++) {
    imu_data_[i].name = info.sensors[i].name;
    RCLCPP_INFO(*logger_, "IMU %zu: %s", i, imu_data_[i].name.c_str());
  }

  if (!build_joint_data_()) {
    RCLCPP_ERROR_STREAM(*logger_, "Failed to build joint data.");
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> LeggedSystemInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

  // joint position, velocity, and effort state interfaces
  for (size_t i = 0; i < joint_data_.size(); ++i) {
    state_interfaces.emplace_back(
      joint_data_[i].name, hardware_interface::HW_IF_POSITION,
      &joint_data_[i].pos_);
    state_interfaces.emplace_back(
      joint_data_[i].name, hardware_interface::HW_IF_VELOCITY,
      &joint_data_[i].vel_);
    state_interfaces.emplace_back(
      joint_data_[i].name, hardware_interface::HW_IF_EFFORT,
      &joint_data_[i].tau_);

    // sometimes we need to read the desired position and velocity
    state_interfaces.emplace_back(
      joint_data_[i].name, hardware_interface::HW_IF_POSITION_DES,
      &joint_data_[i].pos_des_);
    state_interfaces.emplace_back(
      joint_data_[i].name, hardware_interface::HW_IF_VELOCITY_DES,
      &joint_data_[i].vel_des_);
  }

  // IMU interface
  for (size_t i = 0; i < imu_data_.size(); i++) {
    state_interfaces.emplace_back(imu_data_[i].name, "orientation.x", &imu_data_[i].quat_[0]);
    state_interfaces.emplace_back(imu_data_[i].name, "orientation.y", &imu_data_[i].quat_[1]);
    state_interfaces.emplace_back(imu_data_[i].name, "orientation.z", &imu_data_[i].quat_[2]);
    state_interfaces.emplace_back(imu_data_[i].name, "orientation.w", &imu_data_[i].quat_[3]);
    state_interfaces.emplace_back(
      imu_data_[i].name, "angular_velocity.x",
      &imu_data_[i].ang_vel_[0]);
    state_interfaces.emplace_back(
      imu_data_[i].name, "angular_velocity.y",
      &imu_data_[i].ang_vel_[1]);
    state_interfaces.emplace_back(
      imu_data_[i].name, "angular_velocity.z",
      &imu_data_[i].ang_vel_[2]);
    state_interfaces.emplace_back(
      imu_data_[i].name, "linear_acceleration.x",
      &imu_data_[i].lin_acc_[0]);
    state_interfaces.emplace_back(
      imu_data_[i].name, "linear_acceleration.y",
      &imu_data_[i].lin_acc_[1]);
    state_interfaces.emplace_back(
      imu_data_[i].name, "linear_acceleration.z",
      &imu_data_[i].lin_acc_[2]);
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> LeggedSystemInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  // joint position, velocity, and effort command interfaces
  for (size_t i = 0; i < joint_data_.size(); ++i) {
    command_interfaces.emplace_back(
      joint_data_[i].name, hardware_interface::HW_IF_POSITION,
      &joint_data_[i].pos_cmd_);
    command_interfaces.emplace_back(
      joint_data_[i].name, hardware_interface::HW_IF_VELOCITY,
      &joint_data_[i].vel_cmd_);
    command_interfaces.emplace_back(
      joint_data_[i].name, hardware_interface::HW_IF_EFFORT,
      &joint_data_[i].ff_cmd_);
    command_interfaces.emplace_back(
      joint_data_[i].name, hardware_interface::HW_IF_KP,
      &joint_data_[i].kp_);
    command_interfaces.emplace_back(
      joint_data_[i].name, hardware_interface::HW_IF_KD,
      &joint_data_[i].kd_);
  }

  return command_interfaces;
}


bool LeggedSystemInterface::valid_state() const
{
  for (const auto & j : joint_data_) {
    if (!std::isfinite(j.pos_) || !std::isfinite(j.vel_) || !std::isfinite(j.tau_)) {return false;}
  }
  for (const auto & imu : imu_data_) {
    double n = 0;
    for (double v : imu.quat_) {
      n += v * v;
    }
    if (!std::isfinite(n) || n <= 1e-12) {return false;}
    for (double v : imu.ang_vel_) {
      if (!std::isfinite(v)) {
        return false;
      }
    }
    for (double v : imu.lin_acc_) {
      if (!std::isfinite(v)) {
        return false;
      }
    }
  }
  return true;
}

bool LeggedSystemInterface::prepare_command()
{
  for (auto & j : joint_data_) {
    for (double v : {j.pos_cmd_, j.vel_cmd_, j.ff_cmd_, j.kp_, j.kd_}) {
      if (!std::isfinite(v) || std::abs(v) > std::numeric_limits<float>::max()) {return false;}
    }
    if (j.kp_ < 0 || j.kd_ < 0) {return false;}
    j.ff_cmd_ = std::clamp(j.ff_cmd_, j.tau_range_[0], j.tau_range_[1]);
  }
  return true;
}

void LeggedSystemInterface::clear_commands()
{
  for (auto & j : joint_data_) {
    j.pos_cmd_ = j.vel_cmd_ = j.ff_cmd_ = j.kp_ = j.kd_ = 0;
  }
}

}  // namespace legged
