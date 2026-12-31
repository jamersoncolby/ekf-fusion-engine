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
  // White noise, std-dev of ONE sample (enters Q as sigma^2 * dt^2).
  double accel_sigma{0.02};  // [m/s^2]
  double gyro_sigma{0.02};   // [rad/s]
  // Bias random walk, continuous-time density as printed on datasheets (enters Q as sigma^2 * dt).
  // Defaults: EuRoC ADIS16448, from imu0/sensor.yaml.
  double gyro_bias_walk_sigma{1.9393e-5};  // [rad/s^2/sqrt(Hz)]
  double accel_bias_walk_sigma{3.0e-3};    // [m/s^3/sqrt(Hz)]
  Eigen::Vector3d g_world{0.0, 0.0, -9.81};
};

class StateEstimator {
 public:
  // 15-DoF Error-State: [position (3), velocity (3), orientation_error (3), gyro_bias (3),
  // accel_bias (3)]. Biases are in the body frame, with measured = true + bias.
  static constexpr int kStateDim = 15;
  // First index of each 3-vector block.
  static constexpr int kPosIdx = 0;
  static constexpr int kVelIdx = 3;
  static constexpr int kThetaIdx = 6;
  static constexpr int kGyroBiasIdx = 9;
  static constexpr int kAccelBiasIdx = 12;
  using StateVec = Eigen::Matrix<double, kStateDim, 1>;
  using CovMat = Eigen::Matrix<double, kStateDim, kStateDim>;

  StateEstimator() = default;
  explicit StateEstimator(const NoiseParams& noise) : noise_(noise) {}
  ~StateEstimator() = default;

  void Initialize(double timestamp_sec, const StateVec& initial_state, const CovMat& initial_cov);

  Status Predict(const ImuMeasurement& imu);
  Status UpdateVision(const VisionPoseMeasurement& vision);

  // Error-state transition F: the derivative of one Predict() step. R_world_body is the orientation
  // BEFORE the step; accel_body and gyro_body are bias-corrected. Public so tests can check it.
  [[nodiscard]] static CovMat ErrorStateTransition(const Eigen::Matrix3d& R_world_body,
                                                   const Eigen::Vector3d& accel_body,
                                                   const Eigen::Vector3d& gyro_body, double dt);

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
