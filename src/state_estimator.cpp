/*
    -- ERROR-STATE EXTENDED KALMAN ESTIMATOR --
    file: state_estimator.cpp
    author: Colby Jamerson
*/


#include "ekf_core/state_estimator.hpp"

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

Status StateEstimator::Predict( [[maybe_unused]] const ImuMeasurement& imu) {
  return Status::kOk;
}

Status StateEstimator::UpdateVision([[maybe_unused]] const VisionPoseMeasurement& vision) {
  return Status::kOk;
}


}