/*
    -- ERROR-STATE EXTENDED KALMAN ESTIMATOR --
    file: state_estimator.cpp
    author: Colby Jamerson
*/

#include "ekf_core/state_estimator.hpp"

#include <cmath>

//- namespace "like a matlab package"
//- class "same as matlab"
namespace ekf_core {

void StateEstimator::Initialize(double timestamp_sec, const StateVec& initial_state,
                                const CovMat& initial_cov) {
  initialized_ = true;
  last_timestamp_sec_ = timestamp_sec;
  x_ = initial_state;
  P_ = initial_cov;
}

Status StateEstimator::Predict(const ImuMeasurement& imu) {
  // --> check-1 <--
  if (!std::isfinite(imu.timestamp_sec) || !imu.linear_accel.allFinite() ||
      !imu.angular_vel.allFinite()) {
    return Status::kInvalidMeasurement;
  }
  // --> check-2 <--
  if (imu.timestamp_sec <= last_timestamp_sec_) {
    return Status::kOutOfOrderTimestamp;
  }

  // TODO: propagate state + covariance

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

  return Status::kOk;
}

}  // namespace ekf_core