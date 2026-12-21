#include "euroc.hpp"

#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdlib>
#include <fstream>
#include <random>

namespace ekf_cli {
namespace {

// Parses one EuRoC CSV row: "<timestamp_ns>,<v0>,<v1>,...". Returns false if the row is
// malformed or has fewer than N numeric fields after the timestamp.
template <std::size_t N>
bool ParseRow(const std::string& line, int64_t& t_ns, std::array<double, N>& values) {
  const char* cursor = line.c_str();
  char* end = nullptr;

  errno = 0;
  const long long t = std::strtoll(cursor, &end, 10);
  if (end == cursor || errno != 0) {
    return false;
  }
  t_ns = static_cast<int64_t>(t);
  cursor = end;

  for (std::size_t i = 0; i < N; ++i) {
    while (*cursor == ',' || *cursor == ' ') {
      ++cursor;
    }
    const double value = std::strtod(cursor, &end);
    if (end == cursor) {
      return false;
    }
    values[i] = value;
    cursor = end;
  }
  return true;
}

bool IsDataLine(const std::string& line) { return !line.empty() && line[0] != '#'; }

}  // namespace

std::vector<EurocImuSample> LoadEurocImu(const std::string& csv_path) {
  std::vector<EurocImuSample> samples;
  std::ifstream file(csv_path);
  if (!file.is_open()) {
    return samples;
  }

  // Columns: timestamp [ns], w_x, w_y, w_z [rad/s], a_x, a_y, a_z [m/s^2]
  std::string line;
  std::array<double, 6> v{};
  while (std::getline(file, line)) {
    if (!IsDataLine(line)) {
      continue;
    }
    EurocImuSample sample;
    if (!ParseRow(line, sample.t_ns, v)) {
      continue;
    }
    sample.w_body = Eigen::Vector3d(v[0], v[1], v[2]);
    sample.a_body = Eigen::Vector3d(v[3], v[4], v[5]);
    samples.push_back(sample);
  }
  return samples;
}

std::vector<EurocGroundTruth> LoadEurocGroundTruth(const std::string& csv_path) {
  std::vector<EurocGroundTruth> poses;
  std::ifstream file(csv_path);
  if (!file.is_open()) {
    return poses;
  }

  // Columns: timestamp [ns], p_xyz [m], q_wxyz, v_xyz [m/s], b_w_xyz [rad/s], b_a_xyz [m/s^2]
  std::string line;
  std::array<double, 16> v{};
  while (std::getline(file, line)) {
    if (!IsDataLine(line)) {
      continue;
    }
    EurocGroundTruth gt;
    if (!ParseRow(line, gt.t_ns, v)) {
      continue;
    }
    gt.p_world = Eigen::Vector3d(v[0], v[1], v[2]);
    gt.q_world_body = Eigen::Quaterniond(v[3], v[4], v[5], v[6]).normalized();  // (w, x, y, z)
    gt.v_world = Eigen::Vector3d(v[7], v[8], v[9]);
    gt.gyro_bias = Eigen::Vector3d(v[10], v[11], v[12]);
    gt.accel_bias = Eigen::Vector3d(v[13], v[14], v[15]);
    poses.push_back(gt);
  }
  return poses;
}

std::vector<SimulatedVisionPose> SimulateVisionFromGroundTruth(
    const std::vector<EurocGroundTruth>& ground_truth, double rate_hz, double sigma_m,
    unsigned int seed) {
  std::vector<SimulatedVisionPose> poses;
  if (ground_truth.empty() || rate_hz <= 0.0 || sigma_m <= 0.0) {
    return poses;
  }

  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, sigma_m);

  const auto period_ns = static_cast<int64_t>(1.0e9 / rate_hz);
  const double duration_s =
      static_cast<double>(ground_truth.back().t_ns - ground_truth.front().t_ns) * 1.0e-9;
  poses.reserve(static_cast<std::size_t>(duration_s * rate_hz) + 1);

  // First pose one period after the start (the filter is initialized at the start).
  int64_t next_t_ns = ground_truth.front().t_ns + period_ns;
  for (const EurocGroundTruth& gt : ground_truth) {
    if (gt.t_ns < next_t_ns) {
      continue;
    }
    const double nx = noise(rng);
    const double ny = noise(rng);
    const double nz = noise(rng);
    poses.push_back(SimulatedVisionPose{gt.t_ns, gt.p_world + Eigen::Vector3d(nx, ny, nz)});
    // Advance to the next slot; the loop also skips over any gaps in the ground truth.
    while (next_t_ns <= gt.t_ns) {
      next_t_ns += period_ns;
    }
  }
  return poses;
}

}  // namespace ekf_cli
