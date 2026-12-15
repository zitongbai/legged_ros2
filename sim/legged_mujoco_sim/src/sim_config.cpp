#include "legged_mujoco_sim/sim_config.hpp"
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "yaml-cpp/yaml.h"

namespace legged::sim
{
namespace fs = std::filesystem;
namespace
{
fs::path resolve(const std::string & path, const fs::path & base)
{
  if (path.rfind("package://", 0) != 0) {return fs::absolute(base / path);}
  const auto slash = path.find('/', 10);
  if (slash == std::string::npos) {throw std::invalid_argument("Invalid URI: " + path);}
  const auto dir = ament_index_cpp::get_package_share_directory(path.substr(10, slash - 10));
  return fs::path(dir) / path.substr(slash + 1);
}
}

SimConfig load_config(const std::string & path)
{
  const auto file = resolve(path, fs::current_path());
  auto yaml = YAML::LoadFile(file);
  const auto sim = yaml["sim"], robot = yaml["robot"];
  SimConfig cfg;
  cfg.model = resolve(sim["mjcf_path"].as<std::string>(), file.parent_path());
  if (sim["arena_path"]) {
    cfg.arena = resolve(sim["arena_path"].as<std::string>(), file.parent_path());
  }
  cfg.keyframe = sim["keyframe"].as<std::string>("");
  cfg.dt = sim["dt"].as<double>(0.001);
  cfg.timeout = sim["cmd_timeout_s"].as<double>(0.1);
  const double rate = sim["state_pub_rate_hz"].as<double>(500);
  const double period = 1.0 / (cfg.dt * rate);
  if (!(cfg.dt >= 1e-6 && cfg.dt <= 0.1 && cfg.timeout > 0 && std::isfinite(cfg.timeout) &&
    period >= 1 && period <= 1e6 && std::abs(period - std::round(period)) < 1e-8))
  {
    throw std::invalid_argument("Invalid timestep, command timeout or non-integral state period");
  }
  cfg.publish_every = static_cast<int>(std::round(period));
  cfg.clock = sim["publish_clock"].as<bool>(false);
  cfg.speculative = sim["use_speculative_contact"].as<bool>(false);
  cfg.root = robot["root_body"].as<std::string>();
  cfg.anchor = robot["anchor_body"].as<std::string>(cfg.root);
  cfg.joints = robot["joint_names"].as<std::vector<std::string>>();
  if (cfg.joints.empty()) {throw std::invalid_argument("No controlled joints");}
  for (const auto & imu : robot["imus"]) {
    cfg.imus.push_back(
      {
        imu["name"].as<std::string>(), imu["frame_id"].as<std::string>(),
        imu["quat_sensor"].as<std::string>(), imu["gyro_sensor"].as<std::string>(),
        imu["acc_sensor"].as<std::string>(), imu["topic"].as<std::string>("")});
  }
  const auto band = sim["elastic_band"];
  if (band) {
    cfg.band = band["enabled"].as<bool>(false);
    cfg.band_body = band["body_name"].as<std::string>(cfg.root);
    cfg.height = band["target_height"].as<double>();
    cfg.stiffness = band["stiffness"].as<double>();
    cfg.damping = band["damping"].as<double>();
    if (!(std::isfinite(cfg.height) && std::isfinite(cfg.stiffness) && std::isfinite(cfg.damping) &&
      cfg.stiffness > 0 && cfg.damping >= 0))
    {
      throw std::invalid_argument("Invalid elastic band");
    }
  }
  return cfg;
}
}  // namespace legged::sim
