#include "legged_rl_controller/core/math_utils.hpp"
#include <cmath>
namespace legged::core
{
bool quat_from_xyzw(const std::array<double, 4> & v, Quat & out)
{
  out = Quat(v[3], v[0], v[1], v[2]);
  const float n = out.norm();
  if (!std::isfinite(n) || n < 1e-6f) {return false;}
  out.normalize();
  return true;
}
Vec3 projected_gravity_b(const Quat & q) {return q.conjugate() * Vec3(0, 0, -1);}
Quat yaw_quat(const Quat & q)
{
  const float angle =
    std::atan2(2 * (q.w() * q.z() + q.x() * q.y()), 1 - 2 * (q.y() * q.y() + q.z() * q.z()));
  return Quat(Eigen::AngleAxisf(angle, Vec3::UnitZ()));
}
Rotation6 yaw_free_rot_tan_norm(const Quat & q)
{
  const auto r = (yaw_quat(q).conjugate() * q).toRotationMatrix();
  Rotation6 result;
  result << r.col(0), r.col(2);
  return result;
}
std::pair<Vec3, Quat> subtract_frame_transforms(
  const Vec3 & p1, const Quat & q1,
  const Vec3 & p2, const Quat & q2)
{
  return {q1.conjugate() * (p2 - p1), q1.conjugate() * q2};
}
Rotation6 rot6d_first_two_cols(const Quat & q)
{
  const auto r = q.toRotationMatrix();
  Rotation6 result;
  result << r(0, 0), r(0, 1), r(1, 0), r(1, 1), r(2, 0), r(2, 1);
  return result;
}
}
