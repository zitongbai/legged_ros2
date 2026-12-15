#include "legged_mujoco_sim/ros/perception.hpp"

#include <filesystem>
#include "legged_mujoco_sim/ros/sim_node.hpp"
#include "yaml-cpp/yaml.h"

namespace legged::sim
{
Perception::Perception(
  const rclcpp::Node::SharedPtr & node, const SimConfig & cfg,
  const PhysicsEngine & physics, const std::string & file)
{
  auto yaml = YAML::LoadFile(file);
  auto sensors = yaml["sensors"];
  auto height = sensors["height_scanner"];
  auto lidar = sensors["lidar"];
  const auto mode = node->declare_parameter<std::string>("perception", "");
  const bool scan = mode.empty() ? height["enabled"].as<bool>(false) :
    mode == "height_scan" || mode == "both";
  const bool raw = mode.empty() ? lidar["enabled"].as<bool>(false) :
    mode == "lidar" || mode == "both";
  if (!scan && !raw && !mode.empty() && mode != "none") {
    throw std::invalid_argument("Unknown perception mode: " + mode);
  }
  const auto base = std::filesystem::path(file).parent_path();
  const std::string prefix = raw ? "/sim/ground_truth/" : "/";
  if (scan) {
    const auto path = base / height["config"].as<std::string>();
    scanner_ = std::make_unique<HeightScanner>(path);
    const auto & grid = scanner_->grid();
    if (grid.frame != cfg.anchor) {throw std::invalid_argument("Elevation frame != anchor_body");}
    scan_every_ = interval(cfg.dt, height["rate_hz"].as<double>(50));
    heights_ = node->create_publisher<Height>(prefix + "height_scan", 1);
    scan_.header.frame_id = grid.frame;
    scan_.resolution = grid.resolution;
    scan_.size_x = grid.nx;
    scan_.size_y = grid.ny;
    scan_.offset_x = grid.offset_x;
    scan_.offset_y = grid.offset_y;
    scan_.ordering = "xy";
  }
  auto io = yaml["ros"];
  if (scan || io["publish_ground_truth"].as<bool>(false)) {
    pose_every_ = interval(cfg.dt, io["pose_rate_hz"].as<double>(100));
    odom_ = node->create_publisher<Odom>(prefix + "odom", 1);
    anchor_ = node->create_publisher<Pose>(prefix + "anchor_pose", 1);
    propagated_ = node->create_publisher<Pose>(prefix + "anchor_pose_propagated", 1);
    motion_.header.frame_id = raw ? "world" : "odom";
    motion_.child_frame_id = cfg.root;
    if (!raw && io["publish_tf"].as<bool>(true)) {
      tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(node);
    }
  }
  if (raw) {
    auto profile = YAML::LoadFile(base / io["sensor_config"].as<std::string>())["lidar"];
    if (profile["cloud_format"].as<std::string>() != "pointcloud2_xyzir_time" ||
      profile["point_time_unit"].as<std::string>() != "ns")
    {
      throw std::invalid_argument("Simulated lidar requires pointcloud2_xyzir_time in ns");
    }
    LidarConfig params;
    params.pattern = lidar["pattern"].as<std::string>();
    params.rate = profile["scan_rate"].as<int>();
    params.lines = profile["scan_lines"].as<int>();
    params.slices = lidar["slices_per_scan"].as<int>();
    params.points_per_second = lidar["points_per_second"].as<int>();
    params.min_range = lidar["min_range"].as<double>();
    params.max_range = lidar["max_range"].as<double>();
    slice_every_ = interval(cfg.dt, static_cast<double>(params.rate) * params.slices);
    const auto calibration = node->declare_parameter<std::string>("lidar_extrinsics_file", "");
    const auto extrinsics = YAML::LoadFile(calibration);
    imu_.header.frame_id = extrinsics["lidar_imu_frame"].as<std::string>();
    points_.header.frame_id = extrinsics["lidar_cloud_frame"].as<std::string>();
    lidar_ = std::make_unique<Lidar>(physics.model(), params, calibration);
    generation_ = physics.generation();
    imu_.orientation_covariance[0] = -1;  // Only angular velocity and specific force are measured.
    imu_pub_ = node->create_publisher<Imu>(profile["imu_topic"].as<std::string>(), 32);
    points_pub_ = node->create_publisher<Points>(profile["cloud_topic"].as<std::string>(), 2);
    reset_ = node->create_client<Reset>("/robot_odom_bridge/reset_odom");
  }
}

bool Perception::due(int64_t tick) const
{
  return (slice_every_ && tick % slice_every_ == 0) ||
         (scan_every_ && tick % scan_every_ == 0) || (pose_every_ && tick % pose_every_ == 0);
}

void Perception::publish(
  int64_t tick, const rclcpp::Time & stamp, const PhysicsEngine & physics, const State & state,
  std::vector<Vector3> * hits)
{
  if (lidar_ && tick % slice_every_ == 0) {
    if (generation_ != physics.generation()) {
      generation_ = physics.generation();
      imu_.orientation_covariance[0] = -1; // Only angular velocity and specific force are measured.
      lidar_->reset();
      pending_ = false;
      if (reset_->service_is_ready()) {
        reset_->async_send_request(std::make_shared<Reset::Request>());
      }
    }
    convert(lidar_->capture(physics.data(), stamp.nanoseconds(), physics.held), imu_);
    imu_.orientation = geometry_msgs::msg::Quaternion();
    imu_.header.stamp = stamp;
    imu_pub_->publish(imu_);
    // Allow one robot_state_publisher period for TF to cover the final slice.
    // The measurement timestamps remain the actual capture times.
    if (!pending_) {pending_ = lidar_->take(frame_);}
    if (pending_ && stamp.nanoseconds() >=
      frame_.stamp_ns + frame_.points.back().offset_ns + 15000000)
    {
      pending_ = false;
      convert(frame_, points_);
      points_pub_->publish(points_);
    }
  }
  if (pose_every_ && tick % pose_every_ == 0) {
    motion_.header.stamp = stamp;
    convert(state.root, motion_);
    odom_->publish(motion_);
    pose_.header = motion_.header;
    convert(state.anchor, pose_.pose);
    anchor_->publish(pose_);
    propagated_->publish(pose_);
    if (tf_) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = motion_.header;
      tf.child_frame_id = motion_.child_frame_id;
      tf.transform.rotation = motion_.pose.pose.orientation;
      tf.transform.translation.x = state.root.position[0];
      tf.transform.translation.y = state.root.position[1];
      tf.transform.translation.z = state.root.position[2];
      tf_->sendTransform(tf);
    }
  }
  if (!scan_every_ || tick % scan_every_ != 0) {return;}
  if (!scanner_->scan(physics.model(), physics.data(), state.anchor, scan_.data, hits)) {
    if (hits) {hits->clear();}
    return;
  }
  scan_.header.stamp = stamp;
  scan_.measurement_stamp = stamp;
  heights_->publish(scan_);
}
}  // namespace legged::sim
