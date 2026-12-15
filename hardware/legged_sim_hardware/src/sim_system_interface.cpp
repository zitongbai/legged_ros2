#include "legged_sim_hardware/sim_system_interface.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>
#include "pluginlib/class_list_macros.hpp"

namespace legged
{
namespace
{
template<class Items>
bool map_names(
  const Items & items, const std::vector<std::string> & names,
  std::vector<size_t> & indices)
{
  std::unordered_set<std::string> unique;
  for (const auto & name : names) {
    if (name.empty() || !unique.insert(name).second) {return false;}
  }
  indices.clear();
  for (const auto & item : items) {
    const auto it = std::find(names.begin(), names.end(), item.name);
    if (it == names.end()) {return false;}
    indices.push_back(it - names.begin());
  }
  return true;
}
}

SimSystemInterface::~SimSystemInterface() {stop();}

bool SimSystemInterface::build_joint_data_()
{
  std::unordered_set<std::string> seen;
  for (const auto & j : joint_data_) {
    if (j.name.empty() || !seen.insert(j.name).second) {return false;}
  }
  for (const auto & imu : imu_data_) {
    if (imu.name.empty() || !seen.insert(imu.name).second) {return false;}
  }
  return !joint_data_.empty();
}

CallbackReturn SimSystemInterface::on_init(const hardware_interface::HardwareInfo & info)
{
  if (LeggedSystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto & params = info.hardware_parameters;
  auto param = [&](const std::string & key, const std::string & fallback) {
      return params.count(key) ? params.at(key) : fallback;
    };
  state_topic_ = param("sim_state_topic", "/sim/low_state");
  cmd_topic_ = param("sim_cmd_topic", "/sim/low_cmd");
  auto clock = param("use_sim_time", "false");
  if (state_topic_.empty() || cmd_topic_.empty() || state_topic_ == cmd_topic_ ||
    (clock != "true" && clock != "false"))
  {
    return CallbackReturn::ERROR;
  }
  sim_time_ = clock == "true";
  return CallbackReturn::SUCCESS;
}

bool SimSystemInterface::accept(const State & s)
{
  if (mapping_fault_) {return false;}
  if (!joints_.empty() && (s.joint_names != joints_ || s.imu_names != imus_)) {
    RCLCPP_ERROR(*logger_, "Simulation state layout changed. Reconfigure the hardware.");
    mapping_fault_ = true;
    return false;
  }
  const auto n = s.joint_names.size();
  if (s.position.size() != n || s.velocity.size() != n || s.effort.size() != n ||
    s.imu_names.size() != s.imus.size() || s.header.stamp.sec < 0 ||
    s.header.stamp.nanosec >= 1000000000U)
  {
    return false;
  }
  for (size_t i = 0; i < n; ++i) {
    if (!std::isfinite(s.position[i]) || !std::isfinite(s.velocity[i]) ||
      !std::isfinite(s.effort[i])) {return false;}
  }
  for (const auto & imu : s.imus) {
    const auto & q = imu.orientation;
    const auto & w = imu.angular_velocity;
    const auto & a = imu.linear_acceleration;
    const double norm2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (!std::isfinite(norm2) || std::abs(norm2 - 1) > 1e-3 ||
      !std::isfinite(w.x) || !std::isfinite(w.y) || !std::isfinite(w.z) ||
      !std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z)) {return false;}
  }
  if (joints_.empty()) {
    if (!map_names(joint_data_, s.joint_names, joint_indices_) ||
      !map_names(imu_data_, s.imu_names, imu_indices_))
    {
      RCLCPP_ERROR_THROTTLE(*logger_, *node_->get_clock(), 2000, "Missing or duplicate names");
      return false;
    }
    joints_ = s.joint_names;
    imus_ = s.imu_names;
  }
  return true;
}

CallbackReturn SimSystemInterface::on_configure(const Lifecycle &)
{
  buffer_.initRT(Sample{});
  joints_.clear();
  imus_.clear();
  mapping_fault_ = false;
  node_ = std::make_shared<rclcpp::Node>(
    "legged_sim_hardware", rclcpp::NodeOptions().use_global_arguments(false)
    .parameter_overrides({rclcpp::Parameter("use_sim_time", sim_time_)}));
  sub_ = node_->create_subscription<State>(
    state_topic_, rclcpp::SensorDataQoS().keep_last(1),
    [this](const State & s) {
      const auto received = node_->now().nanoseconds();
      const auto stamp = static_cast<int64_t>(s.header.stamp.sec) * 1000000000 +
      s.header.stamp.nanosec;
      // /clock and state are independent DDS samples. Never extend freshness into the future.
      const double lead = sim_time_ ? lowstate_timeout_s_ : 0;
      if (received > 0 && stamp > 0 && (stamp - received) * 1e-9 <= lead &&
      (received - stamp) * 1e-9 <= lowstate_timeout_s_ && accept(s))
      {
        buffer_.writeFromNonRT({s, std::min(received, stamp)});
      } else {
        buffer_.writeFromNonRT(Sample{});
      }
    });
  if (enable_lowlevel_write_) {
    zero_ = Command{};
    for (const auto & j : joint_data_) {
      zero_.joint_names.push_back(j.name);
    }
    const auto n = joint_data_.size();
    zero_.position.resize(n);
    zero_.velocity.resize(n);
    zero_.effort.resize(n);
    zero_.kp.resize(n);
    zero_.kd.resize(n);
    pub_ = node_->create_publisher<Command>(cmd_topic_, 1);
  }
  executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  running_ = true;
  thread_ = std::thread(
    [this]() {
      while (running_ && rclcpp::ok()) {executor_->spin_once(std::chrono::milliseconds(50));}
    });
  return CallbackReturn::SUCCESS;
}

CallbackReturn SimSystemInterface::on_activate(const Lifecycle &)
{
  if (pub_) {
    realtime_pub_ = std::make_unique<Publisher>(pub_);
    realtime_pub_->msg_ = zero_;
  }
  clear_commands();
  healthy_ = false;
  active_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn SimSystemInterface::on_deactivate(const Lifecycle &)
{
  active_ = false;
  clear_commands();
  // Join the asynchronous publisher before the final frame so no old command follows it.
  realtime_pub_.reset();
  if (pub_) {
    zero_.header.stamp = node_->now();
    pub_->publish(zero_);
  }
  return CallbackReturn::SUCCESS;
}

void SimSystemInterface::stop()
{
  running_ = false;
  if (executor_) {executor_->cancel();}
  if (thread_.joinable()) {thread_.join();}
  realtime_pub_.reset();
  executor_.reset();
  sub_.reset();
  pub_.reset();
  node_.reset();
}

CallbackReturn SimSystemInterface::on_cleanup(const Lifecycle &)
{
  stop();
  return CallbackReturn::SUCCESS;
}

bool SimSystemInterface::fresh(int64_t now) const
{
  return stamp_ > 0 && now >= stamp_ && (now - stamp_) * 1e-9 <= lowstate_timeout_s_;
}

return_type SimSystemInterface::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  const auto & sample = *buffer_.readFromRT();
  stamp_ = sample.stamp;
  healthy_ = fresh(node_->now().nanoseconds());
  if (!healthy_) {
    for (auto & imu : imu_data_) {
      std::fill_n(imu.quat_, 4, 0.0);
    }
    for (auto & j : joint_data_) {
      j.pos_ = std::numeric_limits<double>::quiet_NaN();
    }
    clear_commands();
    return return_type::OK;
  }
  const auto & s = sample.data;
  for (size_t i = 0; i < joint_data_.size(); ++i) {
    const auto k = joint_indices_[i];
    auto & j = joint_data_[i];
    j.pos_ = s.position[k];
    j.vel_ = s.velocity[k];
    j.tau_ = s.effort[k];
  }
  for (size_t i = 0; i < imu_data_.size(); ++i) {
    const auto & msg = s.imus[imu_indices_[i]];
    auto & imu = imu_data_[i];
    imu.quat_[0] = msg.orientation.x;
    imu.quat_[1] = msg.orientation.y;
    imu.quat_[2] = msg.orientation.z;
    imu.quat_[3] = msg.orientation.w;
    imu.ang_vel_[0] = msg.angular_velocity.x;
    imu.ang_vel_[1] = msg.angular_velocity.y;
    imu.ang_vel_[2] = msg.angular_velocity.z;
    imu.lin_acc_[0] = msg.linear_acceleration.x;
    imu.lin_acc_[1] = msg.linear_acceleration.y;
    imu.lin_acc_[2] = msg.linear_acceleration.z;
  }
  return return_type::OK;
}

void SimSystemInterface::fill_command(Command & cmd, const rclcpp::Time & stamp)
{
  cmd.header.stamp = stamp;
  for (size_t i = 0; i < joint_data_.size(); ++i) {
    auto & j = joint_data_[i];
    cmd.position[i] = j.pos_des_ = j.pos_cmd_;
    cmd.velocity[i] = j.vel_des_ = j.vel_cmd_;
    cmd.effort[i] = j.ff_cmd_;
    cmd.kp[i] = j.kp_;
    cmd.kd[i] = j.kd_;
  }
}

return_type SimSystemInterface::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_ || !realtime_pub_) {return return_type::OK;}
  const auto now = node_->now();
  if (!healthy_ || !fresh(now.nanoseconds()) || !prepare_command()) {clear_commands();}
  if (realtime_pub_->trylock()) {
    fill_command(realtime_pub_->msg_, now);
    realtime_pub_->unlockAndPublish();
  }
  return return_type::OK;
}
}  // namespace legged

PLUGINLIB_EXPORT_CLASS(legged::SimSystemInterface, hardware_interface::SystemInterface)
