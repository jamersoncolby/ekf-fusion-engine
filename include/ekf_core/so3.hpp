
#pragma once
/*
    SO(3) ROTATION HELPERS
    Skew()   : 3-vector -> 3x3 cross-product matrix
    ExpSO3() : rotation vector (axis * angle, rad) -> unit quaternion
*/

#include <Eigen/Dense>

//______ Complete Skew
namespace ekf_core {
inline Eigen::Matrix3d Skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d m;
  m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
  return m;
}

}  // namespace ekf_core

namespace ekf_core {
inline Eigen::Quaterniond ExpSO3(const Eigen::Vector3d& rotvec) {
  const double angle = rotvec.norm();

  if (angle < 1e-9) {
    // Small angle: q ≈ (1, θ/2). Avoids dividing by ~0 below.
    return Eigen::Quaterniond(1.0, 0.5 * rotvec.x(), 0.5 * rotvec.y(), 0.5 * rotvec.z())
        .normalized();
  }
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, rotvec / angle));
}
}  // namespace ekf_core