#pragma once

#include <Eigen/Dense>
#include <cstdint>

namespace ekf_core {

enum class Status { kOk = 0, kOutOfOrderTimestamp, kInvalidMeasurement, kNumericalInstability };

struct ImuMeasurement {
  double timestamp_sec{0.0};
  Eigen::Vector3d linear_accel{Eigen::Vector3d::Zero()};
  Eigen::Vector3d angular_vel{Eigen::Vector3d::Zero()};
};

struct VisionPoseMeasurement {
  double timestamp_sec{0.0};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d pos_covariance{Eigen::Matrix3d::Identity() * 0.01};
};

struct NoiseParams {
  double accel_sigma{0.02};
  double gyro_sigma{0.02};
  Eigen::Vector3d g_world{0.0, 0.0, -9.81};
};

class StateEstimator {
 public:
  // 9-DoF Error-State: [position (3), velocity (3), orientation_error (3)]
  static constexpr int kStateDim = 9;
  using StateVec = Eigen::Matrix<double, kStateDim, 1>;
  using CovMat = Eigen::Matrix<double, kStateDim, kStateDim>;

  StateEstimator() = default;
  ~StateEstimator() = default;

  void Initialize(double timestamp_sec, const StateVec& initial_state, const CovMat& initial_cov);

  Status Predict(const ImuMeasurement& imu);
  Status UpdateVision(const VisionPoseMeasurement& vision);

  [[nodiscard]] double last_timestamp_sec() const { return last_timestamp_sec_; }
  [[nodiscard]] const StateVec& state() const { return x_; }
  [[nodiscard]] const CovMat& covariance() const { return P_; }

 private:
  bool initialized_{false};
  double last_timestamp_sec_{0.0};
  StateVec x_{StateVec::Zero()};
  CovMat P_{CovMat::Identity()};
  Eigen::Quaterniond q_world_body_{Eigen::Quaterniond::Identity()};
  NoiseParams noise_;
};

}  // namespace ekf_core
