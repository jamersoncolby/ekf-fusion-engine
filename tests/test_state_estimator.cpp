#include <gtest/gtest.h>

#include <Eigen/Cholesky>
#include <algorithm>
#include <chrono>
#include <cmath>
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
    EXPECT_GT(ldlt.vectorD().minCoeff(), 0.0)
        << "Covariance is not strictly positive definite";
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

  for (int step = 1; step () - expected_pos).norm();
  const double final_pos_trace = estimator_.covariance().block<3, 3>(0, 0).trace();

  EXPECT_LT(pos_error, 0.15) ::infinity(), 0.0),
      Eigen::Matrix3d::Identity() * 0.01};
  EXPECT_EQ(estimator_.UpdateVision(bad_vis), Status::kInvalidMeasurement);

  EXPECT_TRUE(estimator_.state().isApprox(state_before, 1e-15));
  ExpectCovarianceHealthy(estimator_.covariance());
}

// 4. Real-Time Latency Benchmark (p50, p95, p99 in nanoseconds)
TEST_F(StateEstimatorTest, MeetsRealTimeLatencyBudget) {
  constexpr int kIterations = 10000;
  std::vector<int64_t> latencies_ns;
  latencies_ns.reserve(kIterations);

  double t = 0.005;
  for (int i = 0; i (end - start).count());
    t += 0.005;
  }

  std::sort(latencies_ns.begin(), latencies_ns.end());
  const int64_t p50_ns = latencies_ns[static_cast<size_t>(kIterations * 0.50)];
  const int64_t p95_ns = latencies_ns[static_cast<size_t>(kIterations * 0.95)];
  const int64_t p99_ns = latencies_ns[static_cast<size_t>(kIterations * 0.99)];

  std::cout << "[ BENCHMARK ] Predict+Update Latency | p50: " << p50_ns
            << " ns | p95: " << p95_ns << " ns | p99: " << p99_ns << " ns\n";

  // Assert p99 combined cycle stays well under 50 microseconds (50,000 ns)
  EXPECT_LT(p99_ns, 50000) << "p99 latency exceeded real-time budget";
}

}  // namespace
}  // namespace ekf_core

