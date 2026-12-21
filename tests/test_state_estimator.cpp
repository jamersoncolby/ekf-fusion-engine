#include <gtest/gtest.h>

#include <Eigen/Cholesky>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

#include "ekf_core/state_estimator.hpp"

namespace ekf_core {
namespace {

class StateEstimatorTest : public ::testing::Test {
 protected:
  void SetUp() override {
    StateEstimator::StateVec x0 = StateEstimator::StateVec::Zero();
    StateEstimator::CovMat P0 = StateEstimator::CovMat::Identity() * 0.5;
    estimator_.Initialize(0.0, x0, P0);
  }

  // Helper to verify P remains symmetric and strictly positive-definite
  void ExpectCovarianceHealthy(const StateEstimator::CovMat& P) {
    ASSERT_FALSE(P.array().isNaN().any()) << "Covariance contains NaNs";
    ASSERT_FALSE(P.array().isInf().any()) << "Covariance contains Infs";

    // Symmetry check
    const double asymmetry = (P - P.transpose()).cwiseAbs().maxCoeff();
    EXPECT_LT(asymmetry, 1e-12) << "Covariance matrix lost symmetry";

    // Positive-definiteness check via LDLT decomposition (no matrix inversion)
    Eigen::LDLT<StateEstimator::CovMat> ldlt(P);
    ASSERT_EQ(ldlt.info(), Eigen::Success) << "LDLT decomposition failed";
    EXPECT_GT(ldlt.vectorD().minCoeff(), 0.0) << "Covariance is not strictly positive definite";
  }

  StateEstimator estimator_;
};

// 1. Nominal Convergence & Covariance Shrinkage
TEST_F(StateEstimatorTest, ConvergesOnSyntheticConstantVelocityTrajectory) {
  std::mt19937 rng(42);  // Deterministic seed for CI reproducibility
  std::normal_distribution<double> imu_noise(0.0, 0.02);
  std::normal_distribution<double> vision_noise(0.0, 0.05);

  const double dt = 0.005;  // 200 Hz IMU
  const Eigen::Vector3d true_vel(1.5, -0.5, 0.0);
  const double initial_pos_trace = estimator_.covariance().block<3, 3>(0, 0).trace();

  constexpr int kSteps = 2000;  // 10 s of data
  for (int step = 1; step <= kSteps; ++step) {
    const double t = step * dt;

    // Constant velocity => zero true acceleration; a level IMU at rest reads +9.81 up.
    const ImuMeasurement imu{t,
                             Eigen::Vector3d(imu_noise(rng), imu_noise(rng), 9.81 + imu_noise(rng)),
                             Eigen::Vector3d(imu_noise(rng), imu_noise(rng), imu_noise(rng))};
    ASSERT_EQ(estimator_.Predict(imu), Status::kOk) << "Predict failed at step " << step;

    if (step % 20 == 0) {  // 10 Hz vision pose update
      const Eigen::Vector3d p_world_true = true_vel * t;
      const VisionPoseMeasurement vis{
          t,
          p_world_true + Eigen::Vector3d(vision_noise(rng), vision_noise(rng), vision_noise(rng)),
          Eigen::Matrix3d::Identity() * (0.05 * 0.05)};
      ASSERT_EQ(estimator_.UpdateVision(vis), Status::kOk) << "Update failed at step " << step;
    }
  }

  ExpectCovarianceHealthy(estimator_.covariance());

  const Eigen::Vector3d expected_pos = true_vel * (kSteps * dt);
  const double pos_error = (estimator_.state().segment<3>(0) - expected_pos).norm();
  const double final_pos_trace = estimator_.covariance().block<3, 3>(0, 0).trace();

  EXPECT_LT(pos_error, 0.15) << "Final position error too large: " << pos_error << " m";
  EXPECT_LT(final_pos_trace, initial_pos_trace)
      << "Position uncertainty did not shrink after vision updates";
}

// 2. Out-of-Order Timestamps Are Rejected Before Any State Mutation
TEST_F(StateEstimatorTest, RejectsOutOfOrderTimestampsWithoutMutatingState) {
  const ImuMeasurement imu{0.010, Eigen::Vector3d(0.0, 0.0, 9.81), Eigen::Vector3d::Zero()};
  ASSERT_EQ(estimator_.Predict(imu), Status::kOk);

  const StateEstimator::StateVec state_before = estimator_.state();
  const StateEstimator::CovMat cov_before = estimator_.covariance();

  // IMU sample older than the last accepted one.
  const ImuMeasurement stale_imu{0.005, Eigen::Vector3d(0.0, 0.0, 9.81), Eigen::Vector3d::Zero()};
  EXPECT_EQ(estimator_.Predict(stale_imu), Status::kOutOfOrderTimestamp);

  // Duplicate IMU timestamp (dt = 0) is also rejected.
  EXPECT_EQ(estimator_.Predict(imu), Status::kOutOfOrderTimestamp);

  // Vision pose older than the last accepted timestamp.
  const VisionPoseMeasurement stale_vis{0.005, Eigen::Vector3d::Zero(),
                                        Eigen::Matrix3d::Identity() * 0.01};
  EXPECT_EQ(estimator_.UpdateVision(stale_vis), Status::kOutOfOrderTimestamp);

  EXPECT_TRUE(estimator_.state() == state_before) << "State mutated by a rejected measurement";
  EXPECT_TRUE(estimator_.covariance() == cov_before)
      << "Covariance mutated by a rejected measurement";
  EXPECT_DOUBLE_EQ(estimator_.last_timestamp_sec(), 0.010);
  ExpectCovarianceHealthy(estimator_.covariance());
}

// 3. Non-Finite (NaN / Inf) Measurements Are Rejected Before Any State Mutation
TEST_F(StateEstimatorTest, RejectsNonFiniteMeasurementsWithoutMutatingState) {
  const ImuMeasurement imu{0.005, Eigen::Vector3d(0.0, 0.0, 9.81), Eigen::Vector3d::Zero()};
  ASSERT_EQ(estimator_.Predict(imu), Status::kOk);

  const StateEstimator::StateVec state_before = estimator_.state();
  const StateEstimator::CovMat cov_before = estimator_.covariance();

  const ImuMeasurement nan_imu{0.010,
                               Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(), 0.0, 9.81),
                               Eigen::Vector3d::Zero()};
  EXPECT_EQ(estimator_.Predict(nan_imu), Status::kInvalidMeasurement);

  const VisionPoseMeasurement bad_vis{
      0.010, Eigen::Vector3d(1.0, std::numeric_limits<double>::infinity(), 0.0),
      Eigen::Matrix3d::Identity() * 0.01};
  EXPECT_EQ(estimator_.UpdateVision(bad_vis), Status::kInvalidMeasurement);

  EXPECT_TRUE(estimator_.state() == state_before) << "State mutated by a rejected measurement";
  EXPECT_TRUE(estimator_.covariance() == cov_before)
      << "Covariance mutated by a rejected measurement";
  EXPECT_DOUBLE_EQ(estimator_.last_timestamp_sec(), 0.005);
  ExpectCovarianceHealthy(estimator_.covariance());
}

// 4. Real-Time Latency Benchmark (p50, p95, p99 in nanoseconds)
TEST_F(StateEstimatorTest, MeetsRealTimeLatencyBudget) {
  constexpr int kIterations = 10000;
  std::vector<int64_t> latencies_ns;
  latencies_ns.reserve(kIterations);

  double t = 0.005;
  for (int i = 0; i < kIterations; ++i) {
    // Build inputs outside the timed region so only filter work is measured.
    const ImuMeasurement imu{t, Eigen::Vector3d(0.0, 0.0, 9.81), Eigen::Vector3d(0.0, 0.0, 0.01)};
    const VisionPoseMeasurement vis{t, Eigen::Vector3d::Zero(), Eigen::Matrix3d::Identity() * 0.01};

    const auto start = std::chrono::steady_clock::now();
    const Status predict_status = estimator_.Predict(imu);
    const Status update_status = estimator_.UpdateVision(vis);
    const auto end = std::chrono::steady_clock::now();

    ASSERT_EQ(predict_status, Status::kOk) << "Predict failed at iteration " << i;
    ASSERT_EQ(update_status, Status::kOk) << "Update failed at iteration " << i;
    latencies_ns.push_back(
        std::chrono::duration_cast<std::chrono::nanoseconds>(end - start).count());
    t += 0.005;
  }

  std::sort(latencies_ns.begin(), latencies_ns.end());
  const int64_t p50_ns = latencies_ns[static_cast<size_t>(kIterations * 0.50)];
  const int64_t p95_ns = latencies_ns[static_cast<size_t>(kIterations * 0.95)];
  const int64_t p99_ns = latencies_ns[static_cast<size_t>(kIterations * 0.99)];

  std::cout << "[ BENCHMARK ] Predict+Update Latency | p50: " << p50_ns << " ns | p95: " << p95_ns
            << " ns | p99: " << p99_ns << " ns\n";

  // Assert p99 combined cycle stays well under 50 microseconds (50,000 ns).
  // Only enforced in optimized builds: CMake defines NDEBUG for Release, while Debug builds
  // (-O0, usually with ASan/UBSan) run 10-100x slower, so the timing is meaningless there.
  // Debug builds still run all 10,000 cycles above, which exercises them under the sanitizers.
#ifdef NDEBUG
  EXPECT_LT(p99_ns, 50000) << "p99 latency exceeded real-time budget";
#else
  std::cout << "[ BENCHMARK ] Budget not enforced: unoptimized (Debug) build\n";
#endif
}

}  // namespace
}  // namespace ekf_core
