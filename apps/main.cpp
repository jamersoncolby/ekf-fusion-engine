/*
  MAIN (CPP) - ekf_cli
  Replays a sensor log through ekf_core and writes the estimated trajectory.

  (INPUT) log {synthetic | legacy CSV | EuRoC sequence}
      -> (RUN) estimator: IMU -> Predict(), vision -> UpdateVision()
      -> (WRITE-OUT) trajectory CSV {+ optional MCAP for Foxglove}

  Usage:
    ekf_cli                                   1 s deterministic synthetic replay
    ekf_cli <log.csv>                         legacy CSV ("IMU,t,ax,ay,az,wx,wy,wz" / "VIS,t,x,y,z")
    ekf_cli --euroc /data/euroc/MH_01_easy    EuRoC replay (sequence folder or its mav0/)
  Options:
    --out <file.csv>        trajectory output (default: estimated_trajectory.csv)
    --mcap <file.mcap>      also write MCAP (needs -DEKF_ENABLE_MCAP=ON)
    --vision-rate <hz>      EuRoC simulated vision rate (default 20)
    --vision-sigma <m>      EuRoC simulated vision noise std-dev (default 0.02)
    --seed <n>              noise seed (default 42)
    --no-bias-comp          EuRoC: don't subtract ground-truth initial IMU biases

  State-vector contract with ekf_core (StateEstimator::StateVec, 15 entries):
    [0..2] p_world, [3..5] v_world, [6..8] orientation as a rotation vector (axis * angle)
    such that q_world_body = ExpSO3(x.segment<3>(6)),
    [9..11] gyro bias [rad/s], [12..14] accel bias [m/s^2], both in the body frame.
*/

//______ Standard C++ Libraries
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

//______ Custom C++ Libraries
#include "ekf_core/so3.hpp"
#include "ekf_core/state_estimator.hpp"
#include "euroc.hpp"
#ifdef EKF_WITH_MCAP
#include "mcap_export.hpp"
#endif

namespace {

using ekf_core::StateEstimator;

//____________________________________________________//
//***************** Variable Definition **************/

//______ EVENT (one sensor sample, time-ordered)
enum class EventType { kImu, kVision };

struct LogRecord {
  EventType type{EventType::kImu};
  double timestamp_sec{0.0};                    // seconds since replay start (what the filter sees)
  int64_t timestamp_ns{0};                      // absolute time (for MCAP / ground-truth lookup)
  Eigen::Vector3d v1{Eigen::Vector3d::Zero()};  // IMU: accel [m/s^2] | VIS: p_world [m]
  Eigen::Vector3d v2{Eigen::Vector3d::Zero()};  // IMU: gyro [rad/s]  | VIS: unused
};

//______ INITIAL COVARIANCE
// `nav_variance` applies to position, velocity and attitude. The biases get their own 1-sigma
// values: EuRoC MH_01's largest true biases are 0.078 rad/s and 0.137 m/s^2.
StateEstimator::CovMat MakeInitialCovariance(double nav_variance) {
  constexpr double kGyroBiasSigma = 0.1;   // [rad/s]
  constexpr double kAccelBiasSigma = 0.2;  // [m/s^2]
  StateEstimator::StateVec variances = StateEstimator::StateVec::Constant(nav_variance);
  variances.segment<3>(StateEstimator::kGyroBiasIdx).setConstant(kGyroBiasSigma * kGyroBiasSigma);
  variances.segment<3>(StateEstimator::kAccelBiasIdx)
      .setConstant(kAccelBiasSigma * kAccelBiasSigma);
  return variances.asDiagonal();
}

//______ REPLAY INPUT (everything main() needs to run one replay)
struct ReplayInput {
  std::vector<LogRecord> events;
  std::vector<ekf_cli::EurocGroundTruth> ground_truth;  // empty unless EuRoC
  int64_t t0_ns{0};
  StateEstimator::StateVec x0{StateEstimator::StateVec::Zero()};
  StateEstimator::CovMat P0{MakeInitialCovariance(0.1)};
  Eigen::Matrix3d vision_pos_covariance{Eigen::Matrix3d::Identity() * (0.05 * 0.05)};
};

//______ COMMAND-LINE OPTIONS
struct Options {
  std::string csv_path;
  std::string euroc_dir;
  std::string out_path{"estimated_trajectory.csv"};
  std::string mcap_path;
  double vision_rate_hz{20.0};
  double vision_sigma_m{0.02};
  unsigned int seed{42};
  bool bias_compensation{true};
};

//____________________________________________________//
//***************** Function Definition **************/

void PrintUsage() {
  std::cout << "Usage: ekf_cli [<log.csv> | --euroc <dir>] [--out file.csv] [--mcap file.mcap]\n"
               "               [--vision-rate hz] [--vision-sigma m] [--seed n] [--no-bias-comp]\n";
}

//______ (PARSE) COMMAND LINE. Returns false on error or --help.
bool ParseArgs(int argc, char** argv, Options& opt) {
  const std::vector<std::string> args(argv + 1, argv + argc);
  try {
    for (std::size_t i = 0; i < args.size(); ++i) {
      const std::string& arg = args[i];
      const bool has_value = i + 1 < args.size();
      if (arg == "-h" || arg == "--help") {
        PrintUsage();
        return false;
      }
      if (arg == "--no-bias-comp") {
        opt.bias_compensation = false;
      } else if (arg == "--euroc" && has_value) {
        opt.euroc_dir = args[++i];
      } else if (arg == "--out" && has_value) {
        opt.out_path = args[++i];
      } else if (arg == "--mcap" && has_value) {
        opt.mcap_path = args[++i];
      } else if (arg == "--vision-rate" && has_value) {
        opt.vision_rate_hz = std::stod(args[++i]);
      } else if (arg == "--vision-sigma" && has_value) {
        opt.vision_sigma_m = std::stod(args[++i]);
      } else if (arg == "--seed" && has_value) {
        opt.seed = static_cast<unsigned int>(std::stoul(args[++i]));
      } else if (!arg.empty() && arg[0] != '-' && opt.csv_path.empty()) {
        opt.csv_path = arg;  // legacy positional CSV log
      } else {
        std::cerr << "[ERROR] Unknown or incomplete argument: " << arg << "\n";
        PrintUsage();
        return false;
      }
    }
  } catch (const std::exception& e) {
    std::cerr << "[ERROR] Bad numeric argument (" << e.what() << ")\n";
    return false;
  }

  if (!opt.csv_path.empty() && !opt.euroc_dir.empty()) {
    std::cerr << "[ERROR] Give either a CSV log or --euroc, not both\n";
    return false;
  }
  if (opt.vision_rate_hz <= 0.0 || opt.vision_sigma_m <= 0.0) {
    std::cerr << "[ERROR] --vision-rate and --vision-sigma must be > 0\n";
    return false;
  }
#ifndef EKF_WITH_MCAP
  if (!opt.mcap_path.empty()) {
    std::cerr << "[ERROR] --mcap needs ekf_cli built with -DEKF_ENABLE_MCAP=ON\n";
    return false;
  }
#endif
  return true;
}

int64_t SecondsToNs(double t_sec) { return static_cast<int64_t>(std::llround(t_sec * 1.0e9)); }

//______ (GENERATE) SYNTHETIC LOG: 1 s, 200 Hz IMU at rest, 10 Hz vision on a constant-velocity line
ReplayInput GenerateSyntheticInput() {
  ReplayInput in;
  in.events.reserve(250);
  const double dt = 0.005;  // 200 Hz
  for (int i = 1; i <= 200; ++i) {
    const double t = i * dt;
    in.events.push_back({EventType::kImu, t, SecondsToNs(t), Eigen::Vector3d(0.0, 0.0, 9.81),
                         Eigen::Vector3d::Zero()});
    if (i % 20 == 0) {  // 10 Hz vision pose update
      in.events.push_back({EventType::kVision, t, SecondsToNs(t),
                           Eigen::Vector3d(1.5 * t, -0.5 * t, 0.0), Eigen::Vector3d::Zero()});
    }
  }
  in.x0.segment<3>(3) = Eigen::Vector3d(1.5, -0.5, 0.0);  // initial velocity
  return in;
}

//______ (LOAD) LEGACY CSV LOG
bool LoadCsvInput(const std::string& path, ReplayInput& in) {
  std::ifstream file(path);
  if (!file.is_open()) {
    std::cerr << "[ERROR] Could not open " << path << "\n";
    return false;
  }
  std::string line;
  while (std::getline(file, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::stringstream ss(line);
    std::string type;
    double t = 0.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double wx = 0.0;
    double wy = 0.0;
    double wz = 0.0;
    char comma = ',';
    if (std::getline(ss, type, ',') && (ss >> t >> comma >> x >> comma >> y >> comma >> z)) {
      if (type == "IMU" && (ss >> comma >> wx >> comma >> wy >> comma >> wz)) {
        in.events.push_back({EventType::kImu, t, SecondsToNs(t), Eigen::Vector3d(x, y, z),
                             Eigen::Vector3d(wx, wy, wz)});
      } else if (type == "VIS") {
        in.events.push_back({EventType::kVision, t, SecondsToNs(t), Eigen::Vector3d(x, y, z),
                             Eigen::Vector3d::Zero()});
      }
    }
  }
  if (in.events.empty()) {
    std::cerr << "[ERROR] No valid records in " << path << "\n";
    return false;
  }
  in.x0.segment<3>(3) = Eigen::Vector3d(1.5, -0.5, 0.0);  // matches the synthetic log
  return true;
}

//______ (LOAD) EUROC SEQUENCE: IMU + ground truth, simulated vision from ground truth
bool LoadEurocInput(const Options& opt, ReplayInput& in) {
  namespace fs = std::filesystem;
  fs::path mav0 = opt.euroc_dir;
  if (fs::exists(mav0 / "mav0")) {
    mav0 /= "mav0";  // accept the sequence folder or mav0/ itself
  }
  const fs::path imu_csv = mav0 / "imu0" / "data.csv";
  const fs::path gt_csv = mav0 / "state_groundtruth_estimate0" / "data.csv";

  const std::vector<ekf_cli::EurocImuSample> imu = ekf_cli::LoadEurocImu(imu_csv.string());
  std::vector<ekf_cli::EurocGroundTruth> gt = ekf_cli::LoadEurocGroundTruth(gt_csv.string());
  if (imu.empty() || gt.empty()) {
    std::cerr << "[ERROR] Could not read EuRoC data:\n  " << imu_csv << " (" << imu.size()
              << " rows)\n  " << gt_csv << " (" << gt.size() << " rows)\n";
    return false;
  }

  const ekf_cli::EurocGroundTruth& gt0 = gt.front();
  in.t0_ns = gt0.t_ns;

  // Optionally remove the ground-truth initial biases (--no-bias-comp leaves them to the filter).
  const Eigen::Vector3d b_gyro = opt.bias_compensation ? gt0.gyro_bias : Eigen::Vector3d::Zero();
  const Eigen::Vector3d b_accel = opt.bias_compensation ? gt0.accel_bias : Eigen::Vector3d::Zero();

  in.events.reserve(imu.size() + gt.size() / 2);
  for (const ekf_cli::EurocImuSample& s : imu) {
    // Replay only where ground truth exists (it starts a few seconds after the IMU).
    if (s.t_ns <= gt0.t_ns || s.t_ns > gt.back().t_ns) {
      continue;
    }
    const double t_sec = static_cast<double>(s.t_ns - in.t0_ns) * 1.0e-9;
    in.events.push_back({EventType::kImu, t_sec, s.t_ns, s.a_body - b_accel, s.w_body - b_gyro});
  }

  const std::vector<ekf_cli::SimulatedVisionPose> vision =
      ekf_cli::SimulateVisionFromGroundTruth(gt, opt.vision_rate_hz, opt.vision_sigma_m, opt.seed);
  for (const ekf_cli::SimulatedVisionPose& v : vision) {
    const double t_sec = static_cast<double>(v.t_ns - in.t0_ns) * 1.0e-9;
    in.events.push_back({EventType::kVision, t_sec, v.t_ns, v.p_world, Eigen::Vector3d::Zero()});
  }

  // Time-order all events. stable_sort keeps IMU before vision when timestamps tie,
  // so the filter predicts to time t before correcting at time t.
  std::stable_sort(in.events.begin(), in.events.end(), [](const LogRecord& a, const LogRecord& b) {
    return a.timestamp_ns < b.timestamp_ns;
  });

  // Initial state from the first ground-truth sample.
  const Eigen::AngleAxisd aa_world_body(gt0.q_world_body);
  in.x0.segment<3>(0) = gt0.p_world;
  in.x0.segment<3>(3) = gt0.v_world;
  in.x0.segment<3>(6) = aa_world_body.angle() * aa_world_body.axis();

  // Initial uncertainty: ~1 cm position, ~1 cm/s velocity, ~0.01 rad attitude (1 sigma).
  in.P0 = MakeInitialCovariance(1.0e-4);
  in.vision_pos_covariance =
      Eigen::Matrix3d::Identity() * (opt.vision_sigma_m * opt.vision_sigma_m);
  in.ground_truth = std::move(gt);

  std::cout << "[INFO] EuRoC " << mav0 << ": " << imu.size() << " IMU rows, "
            << in.ground_truth.size() << " ground-truth rows, " << vision.size()
            << " simulated vision poses @ " << opt.vision_rate_hz << " Hz, sigma "
            << opt.vision_sigma_m << " m" << (opt.bias_compensation ? ", bias-compensated" : "")
            << "\n";
  return true;
}

//______ (LOOKUP) GROUND TRUTH AT TIME t (linear position, slerp orientation)
// `cursor` remembers where the last lookup ended; timestamps must be queried in order.
bool GroundTruthAt(const std::vector<ekf_cli::EurocGroundTruth>& gt, int64_t t_ns,
                   std::size_t& cursor, Eigen::Vector3d& p_world,
                   Eigen::Quaterniond& q_world_body) {
  if (gt.empty() || t_ns < gt.front().t_ns || t_ns > gt.back().t_ns) {
    return false;
  }
  while (cursor + 1 < gt.size() && gt[cursor + 1].t_ns < t_ns) {
    ++cursor;
  }
  if (cursor + 1 >= gt.size()) {
    p_world = gt.back().p_world;
    q_world_body = gt.back().q_world_body;
    return true;
  }
  const ekf_cli::EurocGroundTruth& a = gt[cursor];
  const ekf_cli::EurocGroundTruth& b = gt[cursor + 1];
  const double span = static_cast<double>(b.t_ns - a.t_ns);
  const double alpha = span > 0.0 ? static_cast<double>(t_ns - a.t_ns) / span : 0.0;
  p_world = (1.0 - alpha) * a.p_world + alpha * b.p_world;
  q_world_body = a.q_world_body.slerp(alpha, b.q_world_body);
  return true;
}

const char* StatusName(ekf_core::Status status) {
  switch (status) {
    case ekf_core::Status::kOk:
      return "kOk";
    case ekf_core::Status::kOutOfOrderTimestamp:
      return "kOutOfOrderTimestamp";
    case ekf_core::Status::kInvalidMeasurement:
      return "kInvalidMeasurement";
    case ekf_core::Status::kNumericalInstability:
      return "kNumericalInstability";
  }
  return "unknown";
}

}  // namespace

int main(int argc, char** argv) {
  Options opt;
  if (!ParseArgs(argc, argv, opt)) {
    return (argc > 1 && (std::string(argv[1]) == "-h" || std::string(argv[1]) == "--help")) ? 0 : 1;
  }

  //______ INPUT
  ReplayInput in;
  if (!opt.euroc_dir.empty()) {
    if (!LoadEurocInput(opt, in)) {
      return 1;
    }
  } else if (!opt.csv_path.empty()) {
    if (!LoadCsvInput(opt.csv_path, in)) {
      return 1;
    }
    std::cout << "[INFO] Loaded " << in.events.size() << " records from " << opt.csv_path << "\n";
  } else {
    in = GenerateSyntheticInput();
    std::cout << "[INFO] No input log specified. Running deterministic 1.0s synthetic replay.\n";
  }
  const bool has_ground_truth = !in.ground_truth.empty();

  //______ ESTIMATOR
  StateEstimator estimator;
  estimator.Initialize(0.0, in.x0, in.P0);

  //______ OUTPUTS
  std::ofstream out(opt.out_path);
  if (!out.is_open()) {
    std::cerr << "[ERROR] Could not open " << opt.out_path << " for writing\n";
    return 1;
  }
  out << std::setprecision(9);
  out << "timestamp_sec,p_world_x,p_world_y,p_world_z,v_world_x,v_world_y,v_world_z,"
         "pos_cov_trace,gt_p_world_x,gt_p_world_y,gt_p_world_z\n";

#ifdef EKF_WITH_MCAP
  ekf_cli::McapTrajectoryWriter mcap_writer;
  const bool write_mcap = !opt.mcap_path.empty();
  if (write_mcap && !mcap_writer.Open(opt.mcap_path)) {
    return 1;
  }
#endif

  //______ REPLAY LOOP
  std::array<int, 4> status_counts{};  // indexed by ekf_core::Status
  std::size_t gt_cursor = 0;
  double sq_pos_error_sum = 0.0;
  std::size_t pos_error_count = 0;

  for (const LogRecord& rec : in.events) {
    ekf_core::Status status = ekf_core::Status::kOk;
    if (rec.type == EventType::kImu) {
      status = estimator.Predict(ekf_core::ImuMeasurement{rec.timestamp_sec, rec.v1, rec.v2});
    } else {
      status = estimator.UpdateVision(
          ekf_core::VisionPoseMeasurement{rec.timestamp_sec, rec.v1, in.vision_pos_covariance});
    }
    ++status_counts.at(static_cast<std::size_t>(status));
    if (status != ekf_core::Status::kOk) {
      continue;
    }

    const StateEstimator::StateVec& x = estimator.state();
    const double pos_trace = estimator.covariance().block<3, 3>(0, 0).trace();
    out << rec.timestamp_sec << "," << x(0) << "," << x(1) << "," << x(2) << "," << x(3) << ","
        << x(4) << "," << x(5) << "," << pos_trace;

    Eigen::Vector3d gt_p_world = Eigen::Vector3d::Zero();
    Eigen::Quaterniond gt_q_world_body = Eigen::Quaterniond::Identity();
    const bool gt_valid = has_ground_truth && GroundTruthAt(in.ground_truth, rec.timestamp_ns,
                                                            gt_cursor, gt_p_world, gt_q_world_body);
    if (gt_valid) {
      out << "," << gt_p_world.x() << "," << gt_p_world.y() << "," << gt_p_world.z() << "\n";
      // Score after IMU steps only (vision steps have just been pulled toward the measurement).
      if (rec.type == EventType::kImu) {
        sq_pos_error_sum += (x.segment<3>(0) - gt_p_world).squaredNorm();
        ++pos_error_count;
      }
    } else {
      out << ",,,\n";
    }

#ifdef EKF_WITH_MCAP
    if (write_mcap) {
      const Eigen::Quaterniond q_world_body = ekf_core::ExpSO3(x.segment<3>(6));
      mcap_writer.WritePose("/ekf/pose", rec.timestamp_ns, x.segment<3>(0), q_world_body);
      if (gt_valid) {
        mcap_writer.WritePose("/groundtruth/pose", rec.timestamp_ns, gt_p_world, gt_q_world_body);
      }
      if (rec.type == EventType::kVision) {
        mcap_writer.WritePose("/vision/measurement", rec.timestamp_ns, rec.v1,
                              Eigen::Quaterniond::Identity());
      }
    }
#endif
  }

#ifdef EKF_WITH_MCAP
  mcap_writer.Close();
#endif

  //______ SUMMARY
  int rejected = 0;
  std::cout << "[DONE] Wrote " << opt.out_path;
  if (!opt.mcap_path.empty()) {
    std::cout << " and " << opt.mcap_path;
  }
  std::cout << " | " << in.events.size() << " events";
  for (std::size_t i = 0; i < status_counts.size(); ++i) {
    const auto status = static_cast<ekf_core::Status>(i);
    if (status != ekf_core::Status::kOk && status_counts.at(i) > 0) {
      std::cout << " | " << StatusName(status) << ": " << status_counts.at(i);
      rejected += status_counts.at(i);
    }
  }
  std::cout << " | Dropped/Rejected packets: " << rejected << "\n";

  if (pos_error_count > 0) {
    const double rmse_m = std::sqrt(sq_pos_error_sum / static_cast<double>(pos_error_count));
    std::cout << "[RESULT] Position RMSE vs ground truth: " << std::setprecision(4) << rmse_m
              << " m over " << pos_error_count << " IMU steps\n";
  }
  return 0;
}
