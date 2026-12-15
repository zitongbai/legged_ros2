#include "legged_rl_controller/ros/legged_rl_controller.hpp"
#include "legged_rl_controller/core/math_utils.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace legged
{
using controller_interface::CallbackReturn;
namespace
{
std::filesystem::path resolve(const std::string & path)
{
  if (path.rfind("package://", 0) != 0) {return path;}
  auto slash = path.find('/', 10);
  if (slash == std::string::npos) {throw std::invalid_argument("Missing package file");}
  return ament_index_cpp::get_package_share_directory(path.substr(10, slash - 10)) +
         path.substr(slash);
}
}
CallbackReturn LeggedRLController::on_init()
{
  auto_declare<std::string>("policy_config_path", "");
  auto_declare<std::vector<std::string>>("imu_names", {});
  auto_declare<double>("safe_damping_kd", 1.0);
  auto_declare<std::string>("cmd_vel_topic", "cmd_vel");
  auto_declare<std::string>("height_scan_topic", "height_scan");
  auto_declare<std::string>("odom_topic", "odom");
  auto_declare<std::string>("anchor_pose_topic", "anchor_pose");
  auto_declare<std::string>("goal_source", "pose");
  auto_declare<std::string>("goal_frame", "odom");
  auto_declare<std::string>("goal_pose_topic", "goal_pose");
  auto_declare<std::string>("teleop_goal_topic", "teleop/goal_pose");
  auto_declare<double>("goal_timeout_s", 0.5);
  auto_declare<std::string>("diagnostics_topic", "~/diagnostics");
  return LeggedController::on_init();
}

CallbackReturn LeggedRLController::on_configure(const State & previous)
{
  const auto node = get_node();
  try {
    auto spec = core::load_spec(
      resolve(node->get_parameter("policy_config_path").as_string()),
      resolve);
    auto hz = node->get_parameter("update_rate").as_int();
    if (std::abs(hz * spec.dt - 1.0) > 1e-5) {
      throw std::invalid_argument("Controller update_rate must equal 1 / model.dt");
    }
    joint_names_ = spec.joints;
    imu_names_ = node->get_parameter("imu_names").as_string_array();
    if (imu_names_.size() != 1 || imu_names_.front().empty()) {
      throw std::invalid_argument("Exactly one IMU required");
    }
    safe_kd_ = node->get_parameter("safe_damping_kd").as_double();
    policy_ = std::make_unique<core::Policy>();
    policy_->configure(std::move(spec), safe_kd_);
    state_.joint_pos.resize(joint_names_.size());
    state_.joint_vel.resize(joint_names_.size());
    zeros_.assign(joint_names_.size(), 0.f);
    inputs_ = std::make_unique<InputSubscribers>(node, policy_->spec());
    publisher_ = node->create_publisher<Diagnostics>(
      node->get_parameter("diagnostics_topic").as_string(), 1);
    diagnostics_ = std::make_unique<realtime_tools::RealtimePublisher<Diagnostics>>(publisher_);
    diagnostics_->msg_.safety_reason.reserve(64);
    return LeggedController::on_configure(previous);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(node->get_logger(), "Policy configuration failed: %s", error.what());
    return CallbackReturn::FAILURE;
  }
}

CallbackReturn LeggedRLController::on_cleanup(const State &)
{
  diagnostics_.reset();
  publisher_.reset();
  inputs_.reset();
  policy_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn LeggedRLController::on_activate(const State & previous)
{
  auto result = LeggedController::on_activate(previous);
  if (result != CallbackReturn::SUCCESS) {return result;}
  policy_->reset();
  activation_ns_ = get_node()->now().nanoseconds();
  inputs_->activate();
  publisher_->on_activate();
  return result;
}
CallbackReturn LeggedRLController::on_deactivate(const State & previous)
{
  joint_interface_->write_damping_command(safe_kd_);
  publisher_->on_deactivate();
  return LeggedController::on_deactivate(previous);
}

void LeggedRLController::read_robot_state()
{
  const auto n = joint_names_.size();
  auto & imu = *imu_interfaces_.front();
  auto omega = imu.get_angular_velocity();
  state_.root_ang_vel_b = core::Vec3(omega[0], omega[1], omega[2]);
  state_.valid = joint_interface_->read_positions_f(state_.joint_pos.data(), n) &&
    joint_interface_->read_velocities_f(state_.joint_vel.data(), n) &&
    core::quat_from_xyzw(imu.get_orientation(), state_.root_quat);
}
bool LeggedRLController::write_joint_command(const core::PolicyOutput & out)
{
  if (!out.safety_triggered) {
    if (joint_interface_->write_command(
        out.joint_pos_target.data(), zeros_.data(),
        zeros_.data(), out.joint_kp.data(), out.joint_kd.data(), zeros_.size())) {return true;}
    policy_->fault("invalid_command");
  }
  return joint_interface_->write_damping_command(safe_kd_);
}
void LeggedRLController::publish_diagnostics(
  const rclcpp::Time & time, const rclcpp::Duration & period, float step_ms,
  const core::ExternalInput & ext, const core::PolicyOutput & out)
{
  if (!diagnostics_->trylock()) {return;}
  auto & msg = diagnostics_->msg_;
  msg.header.stamp = time;
  msg.inference_time_ms = out.inference_time_ms;
  msg.step_time_ms = step_ms;
  msg.update_period_ms = period.seconds() * 1000;
  msg.safety_triggered = out.safety_triggered;
  msg.safety_reason = out.safety_reason;
  msg.cmd_vel_age_s = ext.velocity_cmd_age_s;
  msg.height_scan_age_s = ext.height_scan_age_s;
  msg.odom_age_s = ext.odom_age_s;
  msg.anchor_pose_age_s = ext.anchor_pose_age_s;
  msg.perception_gate = out.perception_gate;
  diagnostics_->unlockAndPublish();
}

controller_interface::return_type LeggedRLController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  using Clock = std::chrono::steady_clock;
  const auto start = Clock::now();
  read_robot_state();
  const auto ext = inputs_->collect(activation_ns_);
  const auto & out = policy_->step(state_, ext);
  const bool ok = write_joint_command(out);
  const auto elapsed = std::chrono::duration<float, std::milli>(Clock::now() - start);
  publish_diagnostics(time, period, elapsed.count(), ext, out);
  return ok ? controller_interface::return_type::OK : controller_interface::return_type::ERROR;
}
}
PLUGINLIB_EXPORT_CLASS(legged::LeggedRLController, controller_interface::ControllerInterface)
