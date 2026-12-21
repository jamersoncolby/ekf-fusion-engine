#pragma once
/*
  EUROC MAV DATASET I/O (apps only; never used by ekf_core)

  Reads the ASL-format CSVs of one EuRoC sequence (e.g. MH_01_easy/mav0):
    imu0/data.csv                         200 Hz gyro + accel, body frame S (= IMU)
    state_groundtruth_estimate0/data.csv  200 Hz ground truth in world frame R (gravity-aligned, z up)

  EuRoC has no visual poses, so SimulateVisionFromGroundTruth() makes them:
  ground-truth position + Gaussian noise at a chosen rate.

  Dataset: M. Burri et al., "The EuRoC micro aerial vehicle datasets", IJRR 2016.
*/

#include <Eigen/Dense>
#include <cstdint>
#include <string>
#include <vector>

namespace ekf_cli {

struct EurocImuSample {
  int64_t t_ns{0};
  Eigen::Vector3d w_body{Eigen::Vector3d::Zero()};  // angular velocity [rad/s]
  Eigen::Vector3d a_body{Eigen::Vector3d::Zero()};  // specific force [m/s^2]
};

struct EurocGroundTruth {
  int64_t t_ns{0};
  Eigen::Vector3d p_world{Eigen::Vector3d::Zero()};  // [m]
  Eigen::Quaterniond q_world_body{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d v_world{Eigen::Vector3d::Zero()};      // [m/s]
  Eigen::Vector3d gyro_bias{Eigen::Vector3d::Zero()};    // [rad/s], body frame
  Eigen::Vector3d accel_bias{Eigen::Vector3d::Zero()};   // [m/s^2], body frame
};

struct SimulatedVisionPose {
  int64_t t_ns{0};
  Eigen::Vector3d p_world{Eigen::Vector3d::Zero()};  // noisy measured position [m]
};

// Returns an empty vector if the file can't be opened. Malformed rows are skipped.
std::vector<EurocImuSample> LoadEurocImu(const std::string& csv_path);
std::vector<EurocGroundTruth> LoadEurocGroundTruth(const std::string& csv_path);

// Samples ground truth every 1/rate_hz seconds and adds N(0, sigma_m^2) noise per axis.
// sigma_m must be > 0. Deterministic for a given seed.
std::vector<SimulatedVisionPose> SimulateVisionFromGroundTruth(
    const std::vector<EurocGroundTruth>& ground_truth, double rate_hz, double sigma_m,
    unsigned int seed);

}  // namespace ekf_cli
