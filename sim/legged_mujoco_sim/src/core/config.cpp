#include "legged_mujoco_sim/core/config.hpp"
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include "yaml-cpp/yaml.h"

namespace legged::sim
{
namespace fs = std::filesystem;
SimConfig load_config(
  const std::string & path, const std::string & scene, const PackageResolver & package)
{
  const auto file = fs::absolute(path);
  auto resolve = [&](const std::string & name) -> std::string {
      if (name.empty()) {throw std::invalid_argument("Empty model or scene path");}
      if (name.rfind("package://", 0) != 0) {return file.parent_path() / name;}
      if (!package) {throw std::invalid_argument("URI requires package resolver: " + name);}
      return package(name);
    };
  auto yaml = YAML::LoadFile(file);
  const auto sim = yaml["sim"], robot = yaml["robot"];
  SimConfig cfg;
  cfg.model = resolve(sim["mjcf_path"].as<std::string>());
  if (!scene.empty() || sim["arena_path"]) {
    cfg.arena = resolve(scene.empty() ? sim["arena_path"].as<std::string>() : scene);
  }
  cfg.keyframe = sim["keyframe"].as<std::string>("");
  cfg.dt = sim["dt"].as<double>(0.001);
  cfg.timeout = sim["cmd_timeout_s"].as<double>(0.1);
  if (!(cfg.dt >= 1e-6 && cfg.dt <= 0.1 && cfg.timeout > 0 && std::isfinite(cfg.timeout))) {
    throw std::invalid_argument("Invalid timestep or command timeout");
  }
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
        imu["acc_sensor"].as<std::string>()});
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
