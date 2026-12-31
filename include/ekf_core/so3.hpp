
#pragma once
/*
    SO(3) ROTATION HELPERS
    Skew()   : 3-vector -> 3x3 cross-product matrix
    ExpSO3() : rotation vector (axis * angle, rad) -> unit quaternion
    RightJacobianSO3() : Jr, where ExpSO3(phi + d) ~ ExpSO3(phi) * ExpSO3(Jr(phi) * d)
*/

#include <Eigen/Dense>
#include <cmath>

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

inline Eigen::Matrix3d RightJacobianSO3(const Eigen::Vector3d& rotvec) {
  const double angle = rotvec.norm();
  const Eigen::Matrix3d K = Skew(rotvec);

  double a = 0.5;        // (1 - cos(angle)) / angle^2
  double b = 1.0 / 6.0;  // (angle - sin(angle)) / angle^3
  if (angle > 1e-4) {    // below this the limits above are accurate and avoid 0/0
    a = (1.0 - std::cos(angle)) / (angle * angle);
    b = (angle - std::sin(angle)) / (angle * angle * angle);
  }
  return Eigen::Matrix3d::Identity() - a * K + b * K * K;
}
}  // namespace ekf_core