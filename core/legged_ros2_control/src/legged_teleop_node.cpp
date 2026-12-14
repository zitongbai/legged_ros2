#include "legged_ros2_control/legged_teleop_node.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <stdexcept>

namespace legged
{
Teleop::Teleop()
: Node("legged_teleop_node",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
{
  deadzone_ = get_parameter_or("deadzone", 0.05);
  vx_ = get_parameter_or("cmd_vel.scale.lin_vel_x", 1.0);
  vy_ = get_parameter_or("cmd_vel.scale.lin_vel_y", 1.0);
  wz_ = get_parameter_or("cmd_vel.scale.ang_vel_z", 1.0);
  if (!(deadzone_ >= 0 && deadzone_ < 1) || !std::isfinite(vx_) ||
    !std::isfinite(vy_) || !std::isfinite(wz_))
  {
    throw std::invalid_argument("Invalid deadzone or velocity scale");
  }
  std::map<std::string, int64_t> bindings;
  get_parameters("controller_bindings", bindings);
  for (const auto & [name, slot] : bindings) {
    if (slot < 1 || slot > 9 || (slot == 9) != (name == "off") || !slots_[slot].empty()) {
      throw std::invalid_argument("Invalid or duplicate controller binding: " + name);
    }
    slots_[slot] = name;
  }
  velocity_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 1);
  client_ = create_client<Switch>("/controller_manager/switch_controller");
  joy_ = create_subscription<Joy>(
    get_parameter_or<std::string>("joy_topic", "/joy"),
    rclcpp::SensorDataQoS(), [this](const Joy & msg) {handle(msg);});
}

void Teleop::handle(const Joy & msg)
{
  using namespace joy;
  if (msg.axes.size() < AXES || msg.buttons.size() < BUTTONS) {return;}
  auto axis = [&](size_t i) {
      auto v = msg.axes[i];
      return std::isfinite(v) && std::abs(v) > deadzone_ ? std::clamp(v, -1.f, 1.f) : 0.f;
    };
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = vx_ * axis(LY);
  cmd.linear.y = -vy_ * axis(LX);
  cmd.angular.z = -wz_ * axis(RX);
  velocity_->publish(cmd);
  auto rising = [&](size_t i) {return msg.buttons[i] && !pressed_[i];};
  size_t slot = 0;
  if (msg.buttons[LB] && rising(RB)) {
    slot = 9;
  } else if (msg.buttons[LB] || msg.buttons[LT]) {
    for (size_t i = A; i <= Y; ++i) {
      if (rising(i)) {slot = i + (msg.buttons[LB] ? 1 : 5); break;}
    }
  }
  std::copy_n(msg.buttons.begin(), BUTTONS, pressed_.begin());
  if (!slot || (slot != 9 && slots_[slot].empty())) {return;}
  if (!client_->service_is_ready()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Controller manager unavailable");
    return;
  }
  auto request = std::make_shared<Switch::Request>();
  request->strictness = Switch::Request::BEST_EFFORT;
  request->activate_asap = true;
  if (slot != 9) {request->activate_controllers.push_back(slots_[slot]);}
  for (size_t i = 1; i <= 8; ++i) {
    if (i != slot && !slots_[i].empty()) {request->deactivate_controllers.push_back(slots_[i]);}
  }
  client_->async_send_request(
    request, [this](rclcpp::Client<Switch>::SharedFuture future) {
      if (!future.get()->ok) {RCLCPP_WARN(get_logger(), "Controller switch failed");}
    });
}
}
