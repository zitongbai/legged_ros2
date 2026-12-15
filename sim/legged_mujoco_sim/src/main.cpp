#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include "legged_mujoco_sim/viewer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace legged::sim
{
using Toggle = std_srvs::srv::SetBool;
using Reset = std_srvs::srv::Trigger;
using Imu = sensor_msgs::msg::Imu;
using Clock = rosgraph_msgs::msg::Clock;

void run(
  const rclcpp::Node::SharedPtr & node, const SimConfig & cfg, PhysicsEngine & physics,
  Viewer * viewer)
{
  auto states =
    node->create_publisher<State>("/sim/low_state", rclcpp::SensorDataQoS().keep_last(1));
  auto poses = node->create_publisher<Pose>("/sim/root_pose", 1);
  std::vector<rclcpp::Publisher<Imu>::SharedPtr> imus;
  for (const auto & imu : cfg.imus) {
    imus.push_back(imu.topic.empty() ? nullptr : node->create_publisher<Imu>(imu.topic, 1));
  }
  auto clock = cfg.clock ? node->create_publisher<Clock>("/clock", rclcpp::ClockQoS()) : nullptr;
  const auto dt = std::chrono::nanoseconds(std::llround(cfg.dt * 1e9));
  int64_t ticks = 0;
  auto now = [&]() {
      return cfg.clock ? rclcpp::Time((ticks + 1) * dt.count(), RCL_ROS_TIME) : node->now();
    };
  auto commands = node->create_subscription<Command>(
    "/sim/low_cmd", rclcpp::SensorDataQoS().keep_last(1),
    [&](const Command & cmd) {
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
  State state;
  Pose pose;
  Clock stamp;
  mjvPerturb force{};
  using Wall = std::chrono::steady_clock;
  auto next = Wall::now();
  RCLCPP_INFO(
    node->get_logger(), "MuJoCo %s, %zu motors. Initial pose held. Release via /sim/set_hold.",
    mj_versionString(), cfg.joints.size());
  while (rclcpp::ok()) {
    executor.spin_some();
    if (viewer) {viewer->synchronize(physics, force);}
    const auto time = now();
    if (clock) {
      stamp.clock = time;
      clock->publish(stamp);
    }
    physics.step(time.nanoseconds(), &force);
    if (ticks % cfg.publish_every == 0) {
      state.header.stamp = time;
      physics.observe(state, pose);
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

int main(int argc, char ** argv)
{
  using namespace legged::sim;
  const auto args = rclcpp::init_and_remove_ros_arguments(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("legged_mujoco_sim");
  try {
    const auto cfg = load_config(node->declare_parameter<std::string>("config_file", ""));
    PhysicsEngine physics(cfg);
    if (std::find(args.begin(), args.end(), "--headless") != args.end()) {
      run(node, cfg, physics, nullptr);
    } else {
      Viewer viewer(physics);
      std::exception_ptr failure;
      std::thread worker([&]() {
          try {
            run(node, cfg, physics, &viewer);
          } catch (...) {
            failure = std::current_exception();
            rclcpp::shutdown();
          }
        });
      while (rclcpp::ok() && viewer.render()) {}
      if (rclcpp::ok()) {rclcpp::shutdown();}
      worker.join();
      if (failure) {std::rethrow_exception(failure);}
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "%s", e.what());
    if (rclcpp::ok()) {rclcpp::shutdown();}
    return 1;
  }
  return 0;
}
