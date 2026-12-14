/**
 * @file static_controller.cpp
 * @author xiaobaige (zitongbai@outlook.com)
 * @brief
 * @version 0.1
 * @date 2025-08-04
 *
 * @copyright Copyright (c) 2025
 *
 */

#include "legged_ros2_controller/static_controller.hpp"

namespace legged
{

controller_interface::CallbackReturn StaticController::on_init()
{

  if (LeggedController::on_init() != controller_interface::CallbackReturn::SUCCESS) {
    return controller_interface::CallbackReturn::ERROR;
  }

  try {
    param_listener_ = std::make_shared<static_controller::ParamListener>(get_node());
  } catch (const std::exception & e) {
    fprintf(
      stderr, "Exception thrown during StaticController's on_init with message: %s \n",
      e.what());
    return controller_interface::CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn StaticController::on_configure(
  const rclcpp_lifecycle::State & previous_state)
{

  update_parameters_();

  imu_names_.clear(); // Static controller does not use IMU sensors

  kp_.clear();
  kd_.clear();
  default_pos_.clear();

  joint_names_ = params_.joint_names;
  for (const auto & jnt_name : joint_names_) {
    const auto & jnt_cfg = params_.joint_cfg.joint_names_map.at(jnt_name);
    if (!std::isfinite(jnt_cfg.default_pos) || !std::isfinite(jnt_cfg.kp) ||
      !std::isfinite(jnt_cfg.kd) || jnt_cfg.kp < 0 || jnt_cfg.kd < 0)
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Invalid static parameters for %s", jnt_name.c_str());
      return CallbackReturn::FAILURE;
    }
    kp_.push_back(jnt_cfg.kp);
    kd_.push_back(jnt_cfg.kd);
    default_pos_.push_back(jnt_cfg.default_pos);
  }

  if (!std::isfinite(params_.traj_time) || params_.traj_time <= 0) {return CallbackReturn::ERROR;}
  joint_pos_target_.resize(joint_names_.size());
  joint_vel_target_.resize(joint_names_.size());
  zero_ff_.assign(joint_names_.size(), 0.0);
  joint_curves_.resize(joint_names_.size());

  if (LeggedController::on_configure(previous_state) !=
    controller_interface::CallbackReturn::SUCCESS)
  {
    return controller_interface::CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn StaticController::on_activate(
  const rclcpp_lifecycle::State & previous_state)
{

  if (LeggedController::on_activate(previous_state) !=
    controller_interface::CallbackReturn::SUCCESS)
  {
    return controller_interface::CallbackReturn::ERROR;
  }

  if (!joint_interface_->read_positions(joint_pos_target_.data(), joint_pos_target_.size())) {
    LeggedController::on_deactivate(previous_state);
    return CallbackReturn::FAILURE;
  }
  fault_ = false;
  double current_time = get_node()->now().seconds();
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    joint_curves_[i].reset(
      joint_pos_target_[i], default_pos_[i], current_time,
      current_time + params_.traj_time);
  }

  return CallbackReturn::SUCCESS;
}

controller_interface::return_type StaticController::update(
  const rclcpp::Time & time,
  const rclcpp::Duration & /*period*/)
{


  const size_t n = joint_names_.size();
  if (!joint_interface_->read_positions(joint_pos_target_.data(), n)) {fault_ = true;}
  if (!fault_) {
    for (size_t i = 0; i < n; ++i) {
      joint_pos_target_[i] = joint_curves_[i].getPos(time.seconds());
      joint_vel_target_[i] = joint_curves_[i].getVel(time.seconds());
    }
    fault_ = !joint_interface_->write_command(
      joint_pos_target_.data(), joint_vel_target_.data(),
      zero_ff_.data(), kp_.data(), kd_.data(), n);
  }
  if (fault_) {joint_interface_->write_damping_command(0.0);}
  return controller_interface::return_type::OK;
}

controller_interface::CallbackReturn StaticController::on_deactivate(
  const rclcpp_lifecycle::State & previous_state)
{
  joint_interface_->write_damping_command(0.0);
  return LeggedController::on_deactivate(previous_state);
}

void StaticController::update_parameters_()
{
  if (!param_listener_->is_old(params_)) {
    return;
  }
  params_ = param_listener_->get_params();
}

} // namespace legged

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  legged::StaticController, controller_interface::ControllerInterface)
