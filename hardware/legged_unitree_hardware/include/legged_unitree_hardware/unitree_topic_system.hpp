#pragma once
#include <atomic>
#include <chrono>
#include <memory>
#include <thread>
#include <unordered_set>
#include "legged_ros2_control/legged_system_interface.hpp"
#include "realtime_tools/realtime_buffer.hpp"

namespace legged
{
template<class Traits>
class UnitreeTopicSystem : public LeggedSystemInterface
{
  using Clock = std::chrono::steady_clock;
  using State = typename Traits::State;
  using Command = typename Traits::Command;
  using Lifecycle = rclcpp_lifecycle::State;
  struct Sample
  {
    State state{};
    Clock::time_point received{};
  };

public:
  ~UnitreeTopicSystem() override {stop();}

  bool build_joint_data_() override
  {
    const auto & map = Traits::indices();
    if (imu_data_.size() != 1 || joint_data_.size() != map.size()) {return false;}
    std::unordered_set<int> used;
    for (auto & j : joint_data_) {
      auto it = map.find(j.name);
      if (it == map.end()) {return false;}
      j.adr = static_cast<int>(it->second);
      if (!used.insert(j.adr).second) {return false;}
    }
    return true;
  }

  CallbackReturn on_configure(const Lifecycle &) override
  {
    buffer_.initRT(Sample{});
    node_ = std::make_shared<rclcpp::Node>(
      Traits::node_name,
      rclcpp::NodeOptions().use_global_arguments(false));
    sub_ = node_->create_subscription<State>(
      "/lowstate", rclcpp::SensorDataQoS().keep_last(1),
      [this](const State & state) {buffer_.writeFromNonRT({state, Clock::now()});});
    if (enable_lowlevel_write_) {pub_ = node_->create_publisher<Command>("/lowcmd", 1);}
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    running_ = true;
    thread_ = std::thread(
      [this]() {
        while (running_ && rclcpp::ok()) {executor_->spin_once(std::chrono::milliseconds(50));}
      });
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const Lifecycle &) override
  {
    clear_commands();
    cmd_ = Command{};
    Traits::init(cmd_);
    healthy_ = false;
    active_ = true;
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const Lifecycle &) override
  {
    active_ = false;
    clear_commands();
    if (pub_ && healthy_ && fresh()) {publish();}
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const Lifecycle &) override
  {
    stop();
    return CallbackReturn::SUCCESS;
  }

  return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    const auto & sample = *buffer_.readFromRT();
    stamp_ = sample.received;
    const auto & state = sample.state;
    for (auto & j : joint_data_) {
      const auto & motor = state.motor_state[j.adr];
      j.pos_ = motor.q;
      j.vel_ = motor.dq;
      j.tau_ = motor.tau_est;
    }
    auto & imu = imu_data_.front();
    for (size_t i = 0; i < 3; ++i) {
      imu.quat_[i] = state.imu_state.quaternion[i + 1];
      imu.ang_vel_[i] = state.imu_state.gyroscope[i];
      imu.lin_acc_[i] = state.imu_state.accelerometer[i];
    }
    imu.quat_[3] = state.imu_state.quaternion[0];
    healthy_ = fresh() && valid_state();
    if (!healthy_) {
      // Propagate invalidity even if the last numeric sample looked plausible.
      std::fill_n(imu.quat_, 4, 0.0);
      for (auto & j : joint_data_) {j.pos_ = std::numeric_limits<double>::quiet_NaN();}
      clear_commands();
    } else {
      Traits::sync(cmd_, state);
    }
    return return_type::OK;
  }

  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (!active_ || !pub_) {return return_type::OK;}
    if (!healthy_ || !fresh()) {
      clear_commands();
      RCLCPP_WARN_THROTTLE(
        *logger_,
        *node_->get_clock(), 2000, "No fresh valid robot state; output inhibited");
      return return_type::OK;
    }
    if (!prepare_command()) {clear_commands();}
    publish();
    return return_type::OK;
  }

private:
  bool fresh() const
  {
    return stamp_ != Clock::time_point{} &&
           std::chrono::duration<double>(Clock::now() - stamp_).count() <= lowstate_timeout_s_;
  }
  void publish()
  {
    for (auto & j : joint_data_) {
      auto & m = cmd_.motor_cmd[j.adr];
      m.mode = 1;
      m.q = j.pos_des_ = j.pos_cmd_;
      m.dq = j.vel_des_ = j.vel_cmd_;
      m.tau = j.ff_cmd_;
      m.kp = j.kp_;
      m.kd = j.kd_;
    }
    Traits::checksum(cmd_);
    pub_->publish(cmd_);
  }
  void stop()
  {
    running_ = false;
    if (executor_) {executor_->cancel();}
    if (thread_.joinable()) {thread_.join();}
    executor_.reset();
    sub_.reset();
    pub_.reset();
    node_.reset();
  }
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  typename rclcpp::Subscription<State>::SharedPtr sub_;
  typename rclcpp::Publisher<Command>::SharedPtr pub_;
  realtime_tools::RealtimeBuffer<Sample> buffer_;
  std::thread thread_;
  std::atomic<bool> running_{false};
  bool active_{false}, healthy_{false};
  Clock::time_point stamp_{};
  Command cmd_;
};
}
