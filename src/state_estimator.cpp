/*
    -- ERROR-STATE EXTENDED KALMAN ESTIMATOR --
    file: state_estimator.cpp
    author: Colby Jamerson
*/

#include "ekf_core/state_estimator.hpp"

#include <cmath>

#include "ekf_core/so3.hpp"

//- namespace "like a matlab package"
//- class "same as matlab"
namespace ekf_core {

void StateEstimator::Initialize(double timestamp_sec, const StateVec& initial_state,
                                const CovMat& initial_cov) {
  initialized_ = true;
  last_timestamp_sec_ = timestamp_sec;
  x_ = initial_state;
  P_ = initial_cov;
  q_world_body_ = ExpSO3(initial_state.segment<3>(6));
}

StateEstimator::CovMat StateEstimator::ErrorStateTransition(const Eigen::Matrix3d& R_world_body,
                                                            const Eigen::Vector3d& accel_body,
                                                            const Eigen::Vector3d& gyro_body,
                                                            double dt) {
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  CovMat F = CovMat::Identity();  // the bias rows stay identity: a bias only changes by random walk
  F.block<3, 3>(kPosIdx, kVelIdx) = I * dt;
  F.block<3, 3>(kVelIdx, kThetaIdx) = -R_world_body * Skew(accel_body) * dt;
  F.block<3, 3>(kThetaIdx, kThetaIdx) = ExpSO3(-gyro_body * dt).toRotationMatrix();

  // BIAS
  F.block<3, 3>(kVelIdx, kAccelBiasIdx) = -R_world_body * dt;
  F.block<3, 3>(kPosIdx, kAccelBiasIdx) = -0.5 * R_world_body * dt * dt;
  F.block<3, 3>(kPosIdx, kThetaIdx) = -0.5 * R_world_body * Skew(accel_body) * dt * dt;
  F.block<3, 3>(kThetaIdx, kGyroBiasIdx) = -RightJacobianSO3(gyro_body * dt) * dt;

  return F;
}

Status StateEstimator::Predict(const ImuMeasurement& imu) {
  // (Guard) --> check-1 <--
  if (!std::isfinite(imu.timestamp_sec) || !imu.linear_accel.allFinite() ||
      !imu.angular_vel.allFinite()) {
    return Status::kInvalidMeasurement;
  }
  // (Guard) --> check-2 <--
  if (imu.timestamp_sec <= last_timestamp_sec_) {
    return Status::kOutOfOrderTimestamp;
  }

  // (correct) remove the estimated biases; use only accel_body / gyro_body from here on
  // BIAS
  const Eigen::Vector3d accel_body = imu.linear_accel - x_.segment<3>(12);  // kAccelBiasIdx
  const Eigen::Vector3d gyro_body = imu.angular_vel - x_.segment<3>(9);     // kGyroBiasIdx

  // (propagate) state update
  const double dt = imu.timestamp_sec - last_timestamp_sec_;
  const Eigen::Matrix3d R_world_body = q_world_body_.toRotationMatrix();
  const Eigen::Vector3d a_world = R_world_body * accel_body + noise_.g_world;
  x_.segment<3>(0) += x_.segment<3>(3) * dt + 0.5 * a_world * dt * dt;  // p
  x_.segment<3>(3) += a_world * dt;                                     // v
  q_world_body_ = (q_world_body_ * ExpSO3(gyro_body * dt)).normalized();
  Eigen::AngleAxisd aa(q_world_body_);
  x_.segment<3>(6) = aa.angle() * aa.axis();

  // (propagate) state covariance
  const CovMat F = ErrorStateTransition(R_world_body, accel_body, gyro_body, dt);
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  CovMat Q = CovMat::Zero();
  Q.block<3, 3>(3, 3) = I * noise_.accel_sigma * noise_.accel_sigma * dt * dt;
  Q.block<3, 3>(6, 6) = I * noise_.gyro_sigma * noise_.gyro_sigma * dt * dt;
  // BIAS
  Q.block<3, 3>(12, 12) = I * noise_.accel_bias_walk_sigma * noise_.accel_bias_walk_sigma * dt;
  Q.block<3, 3>(9, 9) = I * noise_.gyro_bias_walk_sigma * noise_.gyro_bias_walk_sigma * dt;
  P_ = F * P_ * F.transpose() + Q;

  //- update timestep
  last_timestamp_sec_ = imu.timestamp_sec;

  return Status::kOk;
}

Status StateEstimator::UpdateVision(const VisionPoseMeasurement& vision) {
  // --> check-1 <--
  if (!std::isfinite(vision.timestamp_sec) || !vision.position.allFinite() ||
      !vision.pos_covariance.allFinite()) {
    return Status::kInvalidMeasurement;
  }
  // --> check-2 <--
  if (vision.timestamp_sec < last_timestamp_sec_) {
    return Status::kOutOfOrderTimestamp;
  }

  //- initialize
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  Eigen::Matrix<double, 3, kStateDim> H = Eigen::Matrix<double, 3, kStateDim>::Zero();
  H.block<3, 3>(0, 0) = I;  //- measurement matrix

  const Eigen::Vector3d y = vision.position - x_.segment<3>(0);  //- residual
  const Eigen::Matrix3d S =
      H * P_ * H.transpose() + vision.pos_covariance;  //- innovation covariance

  const Eigen::LDLT<Eigen::Matrix3d> ldlt(S);  // factor S once
  if (ldlt.info() != Eigen::Success || !ldlt.isPositive()) {
    return Status::kNumericalInstability;
  }

  const Eigen::Matrix<double, kStateDim, 3> K = ldlt.solve(H * P_).transpose();  //- gain
  const StateVec dx = K * y;                                                     //- correction

  x_.segment<3>(0) += dx.segment<3>(0);    //- inject
  x_.segment<3>(3) += dx.segment<3>(3);    //- inject
  x_.segment<3>(9) += dx.segment<3>(9);    //- inject bias
  x_.segment<3>(12) += dx.segment<3>(12);  //- inject bias

  q_world_body_ = (q_world_body_ * ExpSO3(dx.segment<3>(6))).normalized();
  Eigen::AngleAxisd aa(q_world_body_);
  x_.segment<3>(6) = aa.angle() * aa.axis();

  const CovMat A = CovMat::Identity() - K * H;                              //- joseph form
  P_ = A * P_ * A.transpose() + K * vision.pos_covariance * K.transpose();  //- joseph form
  P_ = 0.5 * (P_ + P_.transpose());                                         //- symmetrize

  return Status::kOk;
}

}  // namespace ekf_core