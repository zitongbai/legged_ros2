#pragma once
#include <array>
#include <utility>
#include <Eigen/Geometry>
namespace legged::core
{
using Rotation6 = Eigen::Matrix<float, 6, 1>;
using Quat = Eigen::Quaternionf;
using Vec3 = Eigen::Vector3f;
bool quat_from_xyzw(const std::array<double, 4> & xyzw, Quat & out);
Vec3 projected_gravity_b(const Quat & q);
Quat yaw_quat(const Quat & q);
Rotation6 yaw_free_rot_tan_norm(const Quat & q);
std::pair<Vec3, Quat> subtract_frame_transforms(
  const Vec3 & p1, const Quat & q1, const Vec3 & p2, const Quat & q2);
Rotation6 rot6d_first_two_cols(const Quat & q);
}
