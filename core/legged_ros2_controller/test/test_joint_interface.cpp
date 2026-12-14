#include <gtest/gtest.h>
#include "legged_ros2_controller/semantic_components/joint_interface.hpp"

namespace legged
{
TEST(JointInterface, OrderBoundsAndRelease) {
  JointInterface joints({"hip"});
  double values[] = {2, 3, 4};
  hardware_interface::StateInterface states[] = {
    {"hip", "velocity", &values[0]}, {"hip", "effort", &values[1]},
    {"hip", "position", &values[2]}};
  std::vector<hardware_interface::LoanedStateInterface> state;
  for (auto & s : states) {
    state.emplace_back(s);
  }
  ASSERT_TRUE(joints.assign_loaned_state_interfaces(state));
  float pos = 0;
  double vel = 0;
  float oversized[2]{};
  EXPECT_FALSE(joints.read_positions_f(oversized, 2));
  EXPECT_TRUE(joints.read_positions_f(&pos, 1));
  EXPECT_TRUE(joints.read_velocities(&vel, 1));
  EXPECT_FLOAT_EQ(pos, 4);
  EXPECT_DOUBLE_EQ(vel, 2);
  values[2] = NAN;
  EXPECT_FALSE(joints.read_positions_f(&pos, 1));

  double output[5]{};
  hardware_interface::CommandInterface commands[] = {
    {"hip", "kd", &output[0]}, {"hip", "position", &output[1]},
    {"hip", "kp", &output[2]}, {"hip", "effort", &output[3]},
    {"hip", "velocity", &output[4]}};
  std::vector<hardware_interface::LoanedCommandInterface> command;
  for (auto & c : commands) {
    command.emplace_back(c);
  }
  ASSERT_TRUE(joints.assign_loaned_command_interfaces(command));
  float value = 2;
  EXPECT_TRUE(joints.write_command(&value, &value, &value, &value, &value, 1));
  EXPECT_FALSE(joints.write_command(&value, &value, &pos, &value, &value, 1));
  EXPECT_DOUBLE_EQ(output[3], 2);
  ASSERT_TRUE(joints.write_damping_command(0.7));
  EXPECT_DOUBLE_EQ(output[0], 0.7);
  for (size_t i = 1; i < 5; ++i) {
    EXPECT_DOUBLE_EQ(output[i], 0);
  }
  joints.release_interfaces();
  EXPECT_FALSE(joints.read_velocities(&vel, 1));
  EXPECT_FALSE(joints.write_damping_command(1));
}
}
