#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <unitree_hg/msg/imu_state.hpp>

int main(int argc, char ** argv)
{
  using State = unitree_hg::msg::IMUState;
  using Imu = sensor_msgs::msg::Imu;
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("g1_secondary_imu_node");
  auto pub = node->create_publisher<Imu>("/imu_in_torso/data", rclcpp::SensorDataQoS());
  auto sub = node->create_subscription<State>(
    "/secondary_imu", rclcpp::SensorDataQoS(), [&](const State & state) {
      Imu msg;
      // IMUState has no hardware timestamp. Record reception in the ROS clock.
      msg.header.stamp = node->now();
      msg.header.frame_id = "imu_in_torso";
      msg.orientation.w = state.quaternion[0];
      msg.orientation.x = state.quaternion[1];
      msg.orientation.y = state.quaternion[2];
      msg.orientation.z = state.quaternion[3];
      msg.angular_velocity.x = state.gyroscope[0];
      msg.angular_velocity.y = state.gyroscope[1];
      msg.angular_velocity.z = state.gyroscope[2];
      msg.linear_acceleration.x = state.accelerometer[0];
      msg.linear_acceleration.y = state.accelerometer[1];
      msg.linear_acceleration.z = state.accelerometer[2];
      pub->publish(msg);
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
