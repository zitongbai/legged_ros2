#include <cstring>
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "rclcpp/time.hpp"
#include "legged_mujoco_sim/ros/conversions.hpp"

namespace legged::sim
{
void convert(const Cloud & frame, Points & msg)
{
  using Field = sensor_msgs::msg::PointField;
  if (msg.fields.empty()) {
    msg.height = 1;
    msg.is_dense = true;
    sensor_msgs::PointCloud2Modifier layout(msg);
    layout.setPointCloud2Fields(
      6, "x", 1, Field::FLOAT32, "y", 1, Field::FLOAT32, "z", 1, Field::FLOAT32,
      "intensity", 1, Field::FLOAT32, "time", 1, Field::FLOAT32, "ring", 1, Field::UINT16);
    msg.point_step = 24;  // Two padding bytes after the uint16 ring.
  }
  msg.header.stamp = rclcpp::Time(frame.stamp_ns);
  msg.width = frame.points.size();
  msg.row_step = msg.width * msg.point_step;
  msg.data.resize(msg.row_step);
  auto * dst = msg.data.data();
  for (const auto & p : frame.points) {
    const float fields[] = {p.x, p.y, p.z, 1.0f, static_cast<float>(p.offset_ns)};
    std::memcpy(dst, fields, sizeof(fields));
    std::memcpy(dst + sizeof(fields), &p.ring, sizeof(p.ring));
    dst += msg.point_step;
  }
}

void convert(const LowCmd & msg, Command & cmd)
{
  const auto & t = msg.header.stamp;
  cmd.stamp_ns = t.nanosec >= 1000000000U ? 0 :
    static_cast<int64_t>(t.sec) * 1000000000 + t.nanosec;
  cmd.joint_names = msg.joint_names;
  cmd.position = msg.position;
  cmd.velocity = msg.velocity;
  cmd.effort = msg.effort;
  cmd.kp = msg.kp;
  cmd.kd = msg.kd;
}

namespace
{
template<typename T>
void vector(const Vector3 & from, T & to)
{
  to.x = from[0];
  to.y = from[1];
  to.z = from[2];
}

void orientation(const Quaternion & from, geometry_msgs::msg::Quaternion & to)
{
  to.w = from[0];
  to.x = from[1];
  to.y = from[2];
  to.z = from[3];
}
}

void convert(const BodyState & body, geometry_msgs::msg::Pose & pose)
{
  vector(body.position, pose.position);
  orientation(body.orientation, pose.orientation);
}

void convert(const BodyState & body, nav_msgs::msg::Odometry & odom)
{
  convert(body, odom.pose.pose);
  vector(body.linear_velocity, odom.twist.twist.linear);
  vector(body.angular_velocity, odom.twist.twist.angular);
}

void convert(const ImuData & data, Imu & imu)
{
  orientation(data.orientation, imu.orientation);
  vector(data.angular_velocity, imu.angular_velocity);
  vector(data.linear_acceleration, imu.linear_acceleration);
}

void convert(const State & state, const SimConfig & cfg, LowState & msg)
{
  if (msg.joint_names.empty()) {
    msg.joint_names = cfg.joints;
    msg.imus.resize(cfg.imus.size());
    for (const auto & imu : cfg.imus) {
      msg.imu_names.push_back(imu.name);
    }
  }
  msg.position = state.position;
  msg.velocity = state.velocity;
  msg.effort = state.effort;
  for (size_t i = 0; i < state.imus.size(); ++i) {
    auto & imu = msg.imus[i];
    imu.header.stamp = msg.header.stamp;
    imu.header.frame_id = cfg.imus[i].frame;
    convert(state.imus[i], imu);
  }
}
}  // namespace legged::sim
