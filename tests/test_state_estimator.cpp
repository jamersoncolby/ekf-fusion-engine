#include <gtest/gtest.h>

#include <Eigen/Cholesky>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <optional>
#include <random>
#include <vector>

#include "ekf_core/pose_history.hpp"
#include "ekf_core/so3.hpp"
#include "ekf_core/state_estimator.hpp"

namespace ekf_core {
namespace {

// Initial covariance with separate 1-sigma values for the biases (one number does not fit all
// units).
StateEstimator::CovMat MakeInitialCovariance(double nav_variance, double gyro_bias_sigma,
                                             double accel_bias_sigma) {
  StateEstimator::StateVec variances = StateEstimator::StateVec::Constant(nav_variance);
  variances.segment<3>(StateEstimator::kGyroBiasIdx).setConstant(gyro_bias_sigma * gyro_bias_sigma);
  variances.segment<3>(StateEstimator::kAccelBiasIdx)
      .setConstant(accel_bias_sigma * accel_bias_sigma);
  return variances.asDiagonal();
}

class StateEstimatorTest : public ::testing::Test {
 protected:
  void SetUp() override {
    StateEstimator::StateVec x0 = StateEstimator::StateVec::Zero();
    StateEstimator::CovMat P0 = MakeInitialCovariance(0.5, 0.1, 0.2);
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

// 5. Non-Positive-Definite Innovation
TEST_F(StateEstimatorTest, RejectsNonPositiveDefiniteInnovationWithoutMutatingState) {
  const ImuMeasurement imu{0.005, Eigen::Vector3d(0.0, 0.0, 9.81), Eigen::Vector3d::Zero()};
  ASSERT_EQ(estimator_.Predict(imu), Status::kOk);

  const StateEstimator::StateVec state_before = estimator_.state();
  const StateEstimator::CovMat cov_before = estimator_.covariance();

  const VisionPoseMeasurement bad_vis{0.010, Eigen::Vector3d(1.0, 0.0, 0.0),
                                      -1.0 * Eigen::Matrix3d::Identity()};

  EXPECT_EQ(estimator_.UpdateVision(bad_vis), Status::kNumericalInstability);

  EXPECT_TRUE(estimator_.state() == state_before) << "State mutated by a rejected measurement";
  EXPECT_TRUE(estimator_.covariance() == cov_before)
      << "Covariance mutated by a rejected measurement";
  EXPECT_DOUBLE_EQ(estimator_.last_timestamp_sec(), 0.005);
  ExpectCovarianceHealthy(estimator_.covariance());
}

// 6. PoseHistory: interpolates position (lerp) and orientation (slerp) between bracketing poses
TEST(PoseHistoryTest, InterpolatesBetweenBracketingPoses) {
  PoseHistory history;
  const Eigen::Quaterniond q_0deg = Eigen::Quaterniond::Identity();
  const Eigen::Quaterniond q_90deg(Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()));
  const Eigen::Quaterniond q_45deg(Eigen::AngleAxisd(M_PI / 4.0, Eigen::Vector3d::UnitZ()));

  ASSERT_EQ(history.Push(StampedPose{1.0, Eigen::Vector3d(0.0, 0.0, 0.0), q_0deg}), Status::kOk);
  ASSERT_EQ(history.Push(StampedPose{2.0, Eigen::Vector3d(2.0, 4.0, 0.0), q_90deg}), Status::kOk);

  const std::optional<StampedPose> mid = history.Query(1.5);
  ASSERT_TRUE(mid.has_value());
  EXPECT_TRUE(mid->p_world.isApprox(Eigen::Vector3d(1.0, 2.0, 0.0)));
  EXPECT_LT(mid->q_world_body.angularDistance(q_45deg), 1e-9);
}

// 7. PoseHistory: a query exactly on a stored timestamp returns that pose unchanged
TEST(PoseHistoryTest, ReturnsExactPoseOnTimestampHit) {
  PoseHistory history;
  for (int i = 1; i <= 3; ++i) {
    const double t = static_cast<double>(i);
    ASSERT_EQ(
        history.Push(StampedPose{t, Eigen::Vector3d(t, 0.0, 0.0), Eigen::Quaterniond::Identity()}),
        Status::kOk);
  }

  const std::optional<StampedPose> hit = history.Query(2.0);
  ASSERT_TRUE(hit.has_value());
  EXPECT_DOUBLE_EQ(hit->timestamp_sec, 2.0);
  EXPECT_TRUE(hit->p_world.isApprox(Eigen::Vector3d(2.0, 0.0, 0.0)));
}

// 8. PoseHistory: never extrapolates; empty history and out-of-range times return nothing
TEST(PoseHistoryTest, ReturnsNulloptOutsideRange) {
  PoseHistory history;
  EXPECT_FALSE(history.Query(1.0).has_value()) << "Empty history must return nullopt";

  ASSERT_EQ(history.Push(StampedPose{1.0, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity()}),
            Status::kOk);
  ASSERT_EQ(history.Push(StampedPose{2.0, Eigen::Vector3d::Ones(), Eigen::Quaterniond::Identity()}),
            Status::kOk);

  EXPECT_FALSE(history.Query(0.5).has_value()) << "Before oldest must return nullopt";
  EXPECT_FALSE(history.Query(2.5).has_value()) << "After newest must return nullopt";
}

// 9. PoseHistory: out-of-order, duplicate and non-finite pushes are rejected without storing
TEST(PoseHistoryTest, RejectsOutOfOrderAndNonFinitePush) {
  PoseHistory history;
  ASSERT_EQ(history.Push(StampedPose{2.0, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity()}),
            Status::kOk);

  EXPECT_EQ(history.Push(StampedPose{1.0, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity()}),
            Status::kOutOfOrderTimestamp)
      << "Older timestamp must be rejected";
  EXPECT_EQ(history.Push(StampedPose{2.0, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity()}),
            Status::kOutOfOrderTimestamp)
      << "Duplicate timestamp must be rejected (would divide by zero in Query)";

  const Eigen::Vector3d nan_p(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0);
  EXPECT_EQ(history.Push(StampedPose{3.0, nan_p, Eigen::Quaterniond::Identity()}),
            Status::kInvalidMeasurement);

  EXPECT_EQ(history.size(), 1U) << "Rejected pushes must not be stored";
}

// 10. PoseHistory: when full, the oldest poses are overwritten and queries still interpolate
//     correctly across the physical wrap point of the ring buffer
TEST(PoseHistoryTest, OverwritesOldestWhenFull) {
  PoseHistory history;
  const std::size_t total = PoseHistory::kCapacity + 10;  // 522 pushes, t = 0 ... 521
  for (std::size_t i = 0; i < total; ++i) {
    const double t = static_cast<double>(i);
    ASSERT_EQ(
        history.Push(StampedPose{t, Eigen::Vector3d(t, 0.0, 0.0), Eigen::Quaterniond::Identity()}),
        Status::kOk);
  }

  EXPECT_EQ(history.size(), PoseHistory::kCapacity);
  EXPECT_FALSE(history.Query(5.0).has_value()) << "t = 5 should have been overwritten";
  EXPECT_TRUE(history.Query(15.0).has_value()) << "t = 15 should still be stored";

  // t = 511 sits in the last array slot and t = 512 wrapped to slot 0: this query's
  // bracket straddles the wrap, which is exactly where ring-buffer index bugs hide.
  const std::optional<StampedPose> seam = history.Query(511.5);
  ASSERT_TRUE(seam.has_value());
  EXPECT_TRUE(seam->p_world.isApprox(Eigen::Vector3d(511.5, 0.0, 0.0)));
}

// 11. PoseHistory: a non-finite query time returns nothing instead of a garbage pose
TEST(PoseHistoryTest, ReturnsNulloptForNonFiniteQueryTime) {
  PoseHistory history;
  ASSERT_EQ(history.Push(StampedPose{1.0, Eigen::Vector3d::Zero(), Eigen::Quaterniond::Identity()}),
            Status::kOk);
  ASSERT_EQ(history.Push(StampedPose{2.0, Eigen::Vector3d::Ones(), Eigen::Quaterniond::Identity()}),
            Status::kOk);

  EXPECT_FALSE(history.Query(std::numeric_limits<double>::quiet_NaN()).has_value());
}

//______ IMU BIAS ESTIMATION (BIAS-D2)

Eigen::Vector3d LogSO3(const Eigen::Quaterniond& q) {
  const Eigen::AngleAxisd aa(q);
  return aa.angle() * aa.axis();
}

// True motion that turns and accelerates on every axis, so all six biases are observable.
// Integrated with the same step as Predict(), so noise and bias are the only error sources.
struct ExcitedMotion {
  double t{0.0};
  Eigen::Vector3d p_world{Eigen::Vector3d::Zero()};
  Eigen::Vector3d v_world{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond q_world_body{Eigen::Quaterniond::Identity()};

  // Advances by dt and returns the ideal (bias-free, noise-free) IMU sample for that step.
  ImuMeasurement Step(double dt) {
    const Eigen::Vector3d g_world = NoiseParams{}.g_world;
    const Eigen::Vector3d w_body(0.5 * std::sin(0.7 * t), 0.4 * std::cos(0.9 * t),
                                 0.6 * std::sin(0.4 * t));
    const Eigen::Vector3d a_world(1.5 * std::sin(1.1 * t), 1.2 * std::cos(0.8 * t),
                                  0.8 * std::sin(1.7 * t));
    const Eigen::Vector3d a_body = q_world_body.conjugate() * (a_world - g_world);
    p_world += v_world * dt + 0.5 * a_world * dt * dt;
    v_world += a_world * dt;
    q_world_body = (q_world_body * ExpSO3(w_body * dt)).normalized();
    t += dt;
    return ImuMeasurement{t, a_body, w_body};
  }
};

// 12. RightJacobianSO3 matches its definition, including both sides of the small-angle branch
TEST(So3Test, RightJacobianMatchesFiniteDifference) {
  const Eigen::Vector3d axis = Eigen::Vector3d(1.0, -2.0, 0.5).normalized();
  const double eps = 1e-5;
  for (const double angle : {0.0, 0.9e-4, 1.1e-4, 0.01, 1.0}) {
    const Eigen::Vector3d phi = angle * axis;
    Eigen::Matrix3d Jr_numeric;
    for (int j = 0; j < 3; ++j) {
      const Eigen::Vector3d d = eps * Eigen::Vector3d::Unit(j);
      Jr_numeric.col(j) = (LogSO3(ExpSO3(phi).conjugate() * ExpSO3(phi + d)) -
                           LogSO3(ExpSO3(phi).conjugate() * ExpSO3(phi - d))) /
                          (2.0 * eps);
    }
    EXPECT_LT((RightJacobianSO3(phi) - Jr_numeric).cwiseAbs().maxCoeff(), 1e-8)
        << "angle = " << angle;
  }
}

// 13. F is the exact derivative of Predict(). Each error state is nudged by +/-eps through the real
//     Predict(). Central differences are good to ~1e-10 here, so 1e-8 leaves margin but still
//     catches a missing dt^2 term (~1e-4).
TEST(BiasEstimationTest, TransitionMatrixMatchesFiniteDifferences) {
  using StateVec = StateEstimator::StateVec;
  const double dt = 0.005;
  const double eps = 1e-5;
  const ImuMeasurement imu{dt, Eigen::Vector3d(1.0, -2.0, 10.5), Eigen::Vector3d(0.8, -1.2, 1.5)};

  StateVec x0;
  x0 << 1.0, -2.0, 0.5, 0.4, 0.3, -0.6, 0.3, -0.5, 0.8, 0.02, -0.03, 0.04, 0.1, -0.08, 0.12;
  const Eigen::Quaterniond q0_world_body = ExpSO3(x0.segment<3>(StateEstimator::kThetaIdx));

  // One Predict() step from x0 nudged by the error dx (orientation error is applied in body frame).
  const auto step_from = [&](const StateVec& dx) {
    StateVec x = x0 + dx;
    x.segment<3>(StateEstimator::kThetaIdx) =
        LogSO3(q0_world_body * ExpSO3(dx.segment<3>(StateEstimator::kThetaIdx)));
    StateEstimator estimator;
    estimator.Initialize(0.0, x, StateEstimator::CovMat::Identity());
    EXPECT_EQ(estimator.Predict(imu), Status::kOk);
    return StateVec(estimator.state());
  };
  const Eigen::Quaterniond q1_world_body =
      ExpSO3(step_from(StateVec::Zero()).segment<3>(StateEstimator::kThetaIdx));

  StateEstimator::CovMat F_numeric;
  for (int j = 0; j < StateEstimator::kStateDim; ++j) {
    const StateVec x_plus = step_from(eps * StateVec::Unit(j));
    const StateVec x_minus = step_from(-eps * StateVec::Unit(j));
    StateVec diff = x_plus - x_minus;
    diff.segment<3>(StateEstimator::kThetaIdx) =
        LogSO3(q1_world_body.conjugate() * ExpSO3(x_plus.segment<3>(StateEstimator::kThetaIdx))) -
        LogSO3(q1_world_body.conjugate() * ExpSO3(x_minus.segment<3>(StateEstimator::kThetaIdx)));
    F_numeric.col(j) = diff / (2.0 * eps);
  }

  const Eigen::Vector3d gyro_bias = x0.segment<3>(StateEstimator::kGyroBiasIdx);
  const Eigen::Vector3d accel_bias = x0.segment<3>(StateEstimator::kAccelBiasIdx);
  const StateEstimator::CovMat F = StateEstimator::ErrorStateTransition(
      q0_world_body.toRotationMatrix(), imu.linear_accel - accel_bias, imu.angular_vel - gyro_bias,
      dt);

  // Compare block by block so a failure names the block that is wrong.
  const std::array<const char*, 5> names{"dp", "dv", "dtheta", "db_gyro", "db_accel"};
  for (int row = 0; row < 5; ++row) {
    for (int col = 0; col < 5; ++col) {
      const Eigen::Matrix3d F_block = F.block<3, 3>(3 * row, 3 * col);
      const Eigen::Matrix3d F_numeric_block = F_numeric.block<3, 3>(3 * row, 3 * col);
      EXPECT_LT((F_block - F_numeric_block).cwiseAbs().maxCoeff(), 1e-8)
          << "F block (" << names.at(static_cast<std::size_t>(row)) << ", "
          << names.at(static_cast<std::size_t>(col)) << ")\nyours:\n"
          << F_block << "\nfinite difference:\n"
          << F_numeric_block;
    }
  }
}

// 14. Predict() propagates P as F * P * F' + Q, with the expected units in every Q block
TEST(BiasEstimationTest, PredictAppliesTransitionAndProcessNoise) {
  NoiseParams noise;
  noise.accel_sigma = 0.1;
  noise.gyro_sigma = 0.2;
  noise.gyro_bias_walk_sigma = 0.3;
  noise.accel_bias_walk_sigma = 0.4;
  const double dt = 0.005;
  const ImuMeasurement imu{dt, Eigen::Vector3d(1.0, -2.0, 10.5), Eigen::Vector3d(0.8, -1.2, 1.5)};

  StateEstimator::StateVec x0 = StateEstimator::StateVec::Zero();
  x0.segment<3>(StateEstimator::kGyroBiasIdx) = Eigen::Vector3d(0.02, -0.03, 0.04);
  x0.segment<3>(StateEstimator::kAccelBiasIdx) = Eigen::Vector3d(0.1, -0.08, 0.12);
  const StateEstimator::CovMat P0 = MakeInitialCovariance(0.5, 0.1, 0.2);
  StateEstimator estimator(noise);
  estimator.Initialize(0.0, x0, P0);
  ASSERT_EQ(estimator.Predict(imu), Status::kOk);

  StateEstimator::StateVec q_diag = StateEstimator::StateVec::Zero();
  q_diag.segment<3>(StateEstimator::kVelIdx).setConstant(0.1 * 0.1 * dt * dt);
  q_diag.segment<3>(StateEstimator::kThetaIdx).setConstant(0.2 * 0.2 * dt * dt);
  q_diag.segment<3>(StateEstimator::kGyroBiasIdx).setConstant(0.3 * 0.3 * dt);
  q_diag.segment<3>(StateEstimator::kAccelBiasIdx).setConstant(0.4 * 0.4 * dt);

  const StateEstimator::CovMat F = StateEstimator::ErrorStateTransition(
      Eigen::Matrix3d::Identity(), imu.linear_accel - x0.segment<3>(StateEstimator::kAccelBiasIdx),
      imu.angular_vel - x0.segment<3>(StateEstimator::kGyroBiasIdx), dt);
  StateEstimator::CovMat P_expected = F * P0 * F.transpose();
  P_expected.diagonal() += q_diag;
  EXPECT_LT((estimator.covariance() - P_expected).cwiseAbs().maxCoeff(), 1e-12);
}

// 15. With zero bias covariance and zero random walk, the filter reduces to the old 9-state filter.
//     The reference is the v0.2.0 algorithm plus the two second-order F terms added in BIAS-D1.
TEST(BiasEstimationTest, LockedBiasMatchesNineStateFilter) {
  using Vec9 = Eigen::Matrix<double, 9, 1>;
  using Mat9 = Eigen::Matrix<double, 9, 9>;
  NoiseParams noise;
  noise.gyro_bias_walk_sigma = 0.0;
  noise.accel_bias_walk_sigma = 0.0;

  StateEstimator estimator(noise);
  estimator.Initialize(0.0, StateEstimator::StateVec::Zero(), MakeInitialCovariance(0.5, 0.0, 0.0));

  Eigen::Vector3d p_ref = Eigen::Vector3d::Zero();
  Eigen::Vector3d v_ref = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q_ref = Eigen::Quaterniond::Identity();
  Mat9 P_ref = Mat9::Identity() * 0.5;

  std::mt19937 rng(7);
  std::normal_distribution<double> unit_noise(0.0, 1.0);
  const auto noise_vec = [&](double sigma) {
    return Eigen::Vector3d(sigma * unit_noise(rng), sigma * unit_noise(rng),
                           sigma * unit_noise(rng));
  };
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  const Eigen::Matrix3d R_vis = I * (0.02 * 0.02);
  const double dt = 0.005;
  double t_prev = 0.0;
  ExcitedMotion motion;

  for (int step = 1; step <= 2000; ++step) {
    ImuMeasurement imu = motion.Step(dt);
    imu.linear_accel += noise_vec(0.02);
    imu.angular_vel += noise_vec(0.02);
    ASSERT_EQ(estimator.Predict(imu), Status::kOk);

    // Reference predict
    const double h = imu.timestamp_sec - t_prev;
    t_prev = imu.timestamp_sec;
    const Eigen::Matrix3d R = q_ref.toRotationMatrix();
    const Eigen::Vector3d a_world = R * imu.linear_accel + noise.g_world;
    Mat9 F = Mat9::Identity();
    F.block<3, 3>(0, 3) = I * h;
    F.block<3, 3>(0, 6) = -0.5 * R * Skew(imu.linear_accel) * h * h;
    F.block<3, 3>(3, 6) = -R * Skew(imu.linear_accel) * h;
    F.block<3, 3>(6, 6) = ExpSO3(-imu.angular_vel * h).toRotationMatrix();
    p_ref += v_ref * h + 0.5 * a_world * h * h;
    v_ref += a_world * h;
    q_ref = (q_ref * ExpSO3(imu.angular_vel * h)).normalized();
    P_ref = (F * P_ref * F.transpose()).eval();
    P_ref.diagonal().segment<3>(3).array() += std::pow(noise.accel_sigma * h, 2);
    P_ref.diagonal().segment<3>(6).array() += std::pow(noise.gyro_sigma * h, 2);

    if (step % 20 == 0) {
      const Eigen::Vector3d p_meas = motion.p_world + noise_vec(0.02);
      ASSERT_EQ(estimator.UpdateVision(VisionPoseMeasurement{imu.timestamp_sec, p_meas, R_vis}),
                Status::kOk);
      // Reference update
      const Eigen::Matrix3d S = P_ref.topLeftCorner<3, 3>() + R_vis;
      const Eigen::Matrix<double, 9, 3> K = S.ldlt().solve(P_ref.topRows<3>()).transpose();
      const Vec9 dx = K * (p_meas - p_ref);
      p_ref += dx.segment<3>(0);
      v_ref += dx.segment<3>(3);
      q_ref = (q_ref * ExpSO3(dx.segment<3>(6))).normalized();
      Mat9 A = Mat9::Identity();
      A.leftCols<3>() -= K;
      const Mat9 P_joseph = A * P_ref * A.transpose() + K * R_vis * K.transpose();
      P_ref = 0.5 * (P_joseph + P_joseph.transpose());
    }

    const StateEstimator::StateVec& x = estimator.state();
    ASSERT_LT((x.segment<3>(0) - p_ref).norm(), 1e-9) << "position differs at step " << step;
    ASSERT_LT((x.segment<3>(3) - v_ref).norm(), 1e-9) << "velocity differs at step " << step;
    ASSERT_LT(ExpSO3(x.segment<3>(6)).angularDistance(q_ref), 1e-9)
        << "orientation differs at step " << step;
    ASSERT_LT((estimator.covariance().topLeftCorner<9, 9>() - P_ref).cwiseAbs().maxCoeff(), 1e-9)
        << "covariance differs at step " << step;
    ASSERT_TRUE(x.tail<6>().isZero(0.0)) << "a locked bias moved at step " << step;
  }
}

// 16. A constant bias is recovered from position-only vision, given turning and acceleration
TEST(BiasEstimationTest, RecoversConstantBiasOnExcitedTrajectory) {
  const Eigen::Vector3d gyro_bias_true(0.02, -0.03, 0.04);  // [rad/s]
  const Eigen::Vector3d accel_bias_true(0.1, -0.08, 0.12);  // [m/s^2]
  std::mt19937 rng(42);
  std::normal_distribution<double> noise(0.0, 0.02);  // IMU per-sample and vision [m]
  const auto noise_vec = [&]() { return Eigen::Vector3d(noise(rng), noise(rng), noise(rng)); };

  StateEstimator estimator;  // starts with zero bias: it is told nothing about the true values
  estimator.Initialize(0.0, StateEstimator::StateVec::Zero(),
                       MakeInitialCovariance(1e-4, 0.1, 0.2));

  ExcitedMotion motion;
  for (int step = 1; step <= 12000; ++step) {  // 60 s at 200 Hz
    ImuMeasurement imu = motion.Step(0.005);
    imu.linear_accel += accel_bias_true + noise_vec();
    imu.angular_vel += gyro_bias_true + noise_vec();
    ASSERT_EQ(estimator.Predict(imu), Status::kOk);
    if (step % 20 == 0) {  // 10 Hz vision
      ASSERT_EQ(estimator.UpdateVision(
                    VisionPoseMeasurement{imu.timestamp_sec, motion.p_world + noise_vec(),
                                          Eigen::Matrix3d::Identity() * (0.02 * 0.02)}),
                Status::kOk);
    }
  }

  // The filter's own 1-sigma ends near 0.0003 rad/s and 0.008 m/s^2; the limits are 4+ sigma.
  const StateEstimator::StateVec& x = estimator.state();
  const Eigen::Vector3d gyro_error = x.segment<3>(StateEstimator::kGyroBiasIdx) - gyro_bias_true;
  const Eigen::Vector3d accel_error = x.segment<3>(StateEstimator::kAccelBiasIdx) - accel_bias_true;
  EXPECT_LT(gyro_error.cwiseAbs().maxCoeff(), 0.002) << "error: " << gyro_error.transpose();
  EXPECT_LT(accel_error.cwiseAbs().maxCoeff(), 0.035) << "error: " << accel_error.transpose();
}

// 17. Rejected measurements leave a non-zero bias estimate untouched
TEST(BiasEstimationTest, RejectedMeasurementsLeaveBiasUnchanged) {
  StateEstimator::StateVec x0 = StateEstimator::StateVec::Zero();
  x0.tail<6>() << 0.02, -0.03, 0.04, 0.1, -0.08, 0.12;
  StateEstimator estimator;
  estimator.Initialize(1.0, x0, MakeInitialCovariance(0.5, 0.1, 0.2));

  const Eigen::Vector3d nan_vec =
      Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
  const Eigen::Vector3d ones = Eigen::Vector3d::Ones();
  const Eigen::Matrix3d R_vis = Eigen::Matrix3d::Identity() * 0.01;
  EXPECT_EQ(estimator.Predict(ImuMeasurement{0.5, ones, ones}), Status::kOutOfOrderTimestamp);
  EXPECT_EQ(estimator.Predict(ImuMeasurement{1.1, nan_vec, ones}), Status::kInvalidMeasurement);
  EXPECT_EQ(estimator.UpdateVision(VisionPoseMeasurement{0.5, ones, R_vis}),
            Status::kOutOfOrderTimestamp);
  EXPECT_EQ(estimator.UpdateVision(VisionPoseMeasurement{1.1, nan_vec, R_vis}),
            Status::kInvalidMeasurement);
  EXPECT_EQ(estimator.UpdateVision(VisionPoseMeasurement{1.1, ones, -R_vis * 1000.0}),
            Status::kNumericalInstability);
  EXPECT_TRUE(estimator.state() == x0);
}

#ifdef EIGEN_RUNTIME_NO_MALLOC
// 18. Zero-allocation hot paths (Debug only): Eigen aborts if it allocates while this is false
TEST(BiasEstimationTest, HotPathsDoNotAllocate) {
  StateEstimator estimator;
  estimator.Initialize(0.0, StateEstimator::StateVec::Zero(), MakeInitialCovariance(0.5, 0.1, 0.2));
  const ImuMeasurement imu{0.005, Eigen::Vector3d(0.1, 0.2, 9.81), Eigen::Vector3d(0.1, 0.2, 0.3)};
  const VisionPoseMeasurement vis{0.005, Eigen::Vector3d::Ones(), Eigen::Matrix3d::Identity()};

  Eigen::internal::set_is_malloc_allowed(false);
  const Status predict_status = estimator.Predict(imu);
  const Status update_status = estimator.UpdateVision(vis);
  Eigen::internal::set_is_malloc_allowed(true);

  EXPECT_EQ(predict_status, Status::kOk);
  EXPECT_EQ(update_status, Status::kOk);
}
#endif

}  // namespace
}  // namespace ekf_core
