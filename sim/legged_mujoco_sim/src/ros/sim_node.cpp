#include "legged_mujoco_sim/ros/studio_bridge.hpp"
#include "legged_mujoco_sim/ros/perception.hpp"
#include "legged_mujoco_sim/ros/sim_node.hpp"
#include "legged_mujoco_sim/ros/conversions.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "yaml-cpp/yaml.h"
#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <cmath>
#include <vector>
#include "legged_mujoco_sim/studio/studio.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace legged::sim
{
using Toggle = std_srvs::srv::SetBool;
using Reset = std_srvs::srv::Trigger;
using Clock = rosgraph_msgs::msg::Clock;

namespace
{
std::string resolve_uri(const std::string & uri)
{
  const auto slash = uri.find('/', 10);
  if (slash == std::string::npos) {throw std::invalid_argument("Invalid URI: " + uri);}
  const auto dir = ament_index_cpp::get_package_share_directory(uri.substr(10, slash - 10));
  return dir + uri.substr(slash);
}
}

int interval(double dt, double rate)
{
  const double steps = 1.0 / (dt * rate);
  if (!(steps >= 1 && steps <= 1e8 && std::abs(steps - std::round(steps)) < 1e-8)) {
    throw std::invalid_argument("Sensor period must be an integral number of simulation steps");
  }
  return static_cast<int>(std::round(steps));
}

void run(const rclcpp::Node::SharedPtr & node, bool headless)
{
  const auto file = node->declare_parameter<std::string>("config_file", "");
  const auto scene = node->declare_parameter<std::string>("scene", "");
  const auto cfg = load_config(file, scene, resolve_uri);
  const auto yaml = YAML::LoadFile(file);
  const auto sim = yaml["sim"];
  auto io = yaml["ros"] ? yaml["ros"] : yaml["sim"];
  const bool use_clock = io["publish_clock"].as<bool>(sim["publish_clock"].as<bool>(false));
  const double rate = io["state_pub_rate_hz"].as<double>(sim["state_pub_rate_hz"].as<double>(500));
  const int publish_every = interval(cfg.dt, rate);
  PhysicsEngine physics(cfg);
  Perception perception(node, cfg, physics, file);
  std::unique_ptr<Studio> studio;
  std::unique_ptr<StudioBridge> bridge;
  if (!headless) {
    const bool show = node->declare_parameter<bool>("show_height_scan", false);
    studio = std::make_unique<Studio>(physics.model(), perception.has_height_scan(), show);
    if (node->declare_parameter<bool>("studio_teleop", false)) {
      bridge = std::make_unique<StudioBridge>(node, *studio);
    }
  }
  auto states =
    node->create_publisher<LowState>("/sim/low_state", rclcpp::SensorDataQoS().keep_last(1));
  auto poses = node->create_publisher<Pose>("/sim/root_pose", 1);
  std::vector<rclcpp::Publisher<Imu>::SharedPtr> imus;
  for (const auto & imu : yaml["robot"]["imus"]) {
    const auto topic = imu["topic"].as<std::string>("");
    imus.push_back(topic.empty() ? nullptr : node->create_publisher<Imu>(topic, 1));
  }
  auto clock = use_clock ? node->create_publisher<Clock>("/clock", rclcpp::ClockQoS()) : nullptr;
  const auto dt = std::chrono::nanoseconds(std::llround(cfg.dt * 1e9));
  int64_t ticks = 0;
  auto now = [&]() {
      return use_clock ? rclcpp::Time((ticks + 1) * dt.count(), RCL_ROS_TIME) : node->now();
    };
  Command cmd;
  auto commands = node->create_subscription<LowCmd>(
    "/sim/low_cmd", rclcpp::SensorDataQoS().keep_last(1),
    [&](const LowCmd & msg) {
      convert(msg, cmd);
      if (!physics.command(cmd, now().nanoseconds())) {
        RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2000, "Rejected command");
      }
    });
  auto reset = node->create_service<Reset>(
    "/sim/reset", [&](Reset::Request::SharedPtr, Reset::Response::SharedPtr response) {
      physics.reset();
      response->success = true;
      response->message = "Reset to held initial pose";
    });
  auto hold = node->create_service<Toggle>(
    "/sim/set_hold", [&](Toggle::Request::SharedPtr req, Toggle::Response::SharedPtr response) {
      physics.held = req->data;
      response->success = true;
      response->message = physics.held ? "Holding" : "Running";
    });
  auto band = node->create_service<Toggle>(
    "/sim/set_elastic_band",
    [&](Toggle::Request::SharedPtr req, Toggle::Response::SharedPtr response) {
      response->success = physics.has_band();
      physics.band = physics.has_band() && req->data;
      response->message = !physics.has_band() ? "Band not configured" :
      (physics.band ? "Band enabled" : "Band disabled");
    });

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  LowState state;
  State sample;
  Pose pose;
  Clock stamp;
  using Wall = std::chrono::steady_clock;
  auto next = Wall::now();
  RCLCPP_INFO(
    node->get_logger(), "MuJoCo %s, %zu motors. Initial pose held. Release via /sim/set_hold.",
    mj_versionString(), cfg.joints.size());
  while (rclcpp::ok()) {
    executor.spin_some();
    if (studio && !studio->synchronize(physics)) {break;}
    const auto time = now();
    if (clock) {
      stamp.clock = time;
      clock->publish(stamp);
    }
    if (bridge) {bridge->publish(time);}
    physics.step(time.nanoseconds());
    const bool sense = perception.due(ticks);
    if (ticks % publish_every == 0 || sense) {physics.observe(sample);}
    if (sense) {
      perception.publish(ticks, time, physics, sample, studio ? studio->height_hits() : nullptr);
    }
    if (ticks % publish_every == 0) {
      state.header.stamp = time;
      convert(sample, cfg, state);
      pose.header.stamp = time;
      pose.header.frame_id = "world";
      convert(sample.root, pose.pose);
      states->publish(state);
      poses->publish(pose);
      for (size_t i = 0; i < imus.size(); ++i) {
        if (imus[i]) {imus[i]->publish(state.imus[i]);}
      }
    }
    ++ticks;
    next += dt;
    if (Wall::now() - next > dt * 10) {next = Wall::now();}
    std::this_thread::sleep_until(next);
  }
}
}  // namespace legged::sim
