#include <gtest/gtest.h>
#include "legged_rl_controller/core/math_utils.hpp"
namespace legged::core
{
TEST(Math, MixedRotation) {
  const float pi = std::acos(-1.f);
  Quat q(Eigen::AngleAxisf(pi / 9, Vec3::UnitY()) * Eigen::AngleAxisf(pi / 6, Vec3::UnitX()));
  EXPECT_TRUE(yaw_quat(q).isApprox(Quat::Identity(), 1e-5f));
  Quat converted;
  ASSERT_TRUE(quat_from_xyzw({q.x(), q.y(), q.z(), q.w()}, converted));
  EXPECT_TRUE(converted.isApprox(q));
  EXPECT_FALSE(quat_from_xyzw({0, 0, 0, 0}, converted));
  Rotation6 tangent;
  tangent << 0.93969262, 0, -0.34202014, 0.29619813, -0.5, 0.81379768;
  EXPECT_TRUE(yaw_free_rot_tan_norm(q).isApprox(tangent, 1e-5f));
  Rotation6 tracking;
  tracking << 0.93969262, 0.17101007, 0, 0.8660254, -0.34202014, 0.46984631;
  EXPECT_TRUE(rot6d_first_two_cols(q).isApprox(tracking, 1e-5f));
  EXPECT_TRUE(projected_gravity_b(q).isApprox(Vec3(0.34202014, -0.46984631, -0.81379768), 1e-5f));
  Quat yaw(Eigen::AngleAxisf(pi / 2, Vec3::UnitZ()));
  EXPECT_TRUE(yaw_quat(yaw * q).isApprox(yaw, 1e-5f));
  EXPECT_TRUE(yaw_free_rot_tan_norm(yaw * q).isApprox(tangent, 1e-5f));
  auto relative = subtract_frame_transforms(Vec3(2, 1, 3), yaw, Vec3(2, 2, 3), yaw * q);
  EXPECT_TRUE(relative.first.isApprox(Vec3::UnitX(), 1e-5f));
  EXPECT_TRUE(relative.second.isApprox(q, 1e-5f));
}
}
