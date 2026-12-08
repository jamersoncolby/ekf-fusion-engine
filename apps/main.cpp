#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "ekf_core/state_estimator.hpp"

namespace {

struct LogRecord {
  std::string type;  // "IMU" or "VIS"
  double timestamp_sec{0.0};
  Eigen::Vector3d v1{Eigen::Vector3d::Zero()};
  Eigen::Vector3d v2{Eigen::Vector3d::Zero()};
};

std::vector<LogRecord> GenerateSyntheticLog() {
  std::vector<LogRecord> records;
  records.reserve(250);
  const double dt = 0.005;  // 200 Hz
  for (int i = 1; i <= 200; ++i) {
    const double t = i * dt;
    records.push_back({"IMU", t, Eigen::Vector3d(0.0, 0.0, 9.81), Eigen::Vector3d::Zero()});
    if (i % 20 == 0) {  // 10 Hz vision pose update
      records.push_back({"VIS", t, Eigen::Vector3d(1.5 * t, -0.5 * t, 0.0), Eigen::Vector3d::Zero()});
    }
  }
  return records;
}

std::vector<LogRecord> LoadCsvLog(const std::string& path) {
  std::ifstream file(path);
  if (!file.is_open()) {
    return {};
  }
  std::vector<LogRecord> records;
  std::string line;
  while (std::getline(file, line)) {
    if (line.empty() || line[0] == '#') continue;
    std::stringstream ss(line);
    std::string type;
    double t = 0.0, x = 0.0, y = 0.0, z = 0.0, wx = 0.0, wy = 0.0, wz = 0.0;
    char comma = ',';
    if (std::getline(ss, type, ',') && (ss >> t >> comma >> x >> comma >> y >> comma >> z)) {
      if (type == "IMU" && (ss >> comma >> wx >> comma >> wy >> comma >> wz)) {
        records.push_back({type, t, Eigen::Vector3d(x, y, z), Eigen::Vector3d(wx, wy, wz)});
      } else if (type == "VIS") {
        records.push_back({type, t, Eigen::Vector3d(x, y, z), Eigen::Vector3d::Zero()});
      }
    }
  }
  return records;
}

}  // namespace

int main(int argc, char** argv) {
  std::vector<LogRecord> log;
  if (argc > 1) {
    log = LoadCsvLog(argv[1]);
    if (log.empty()) {
      std::cerr << "[ERROR] Failed to read valid records from: " << argv[1] << "\n";
      return 1;
    }
    std::cout << "[INFO] Loaded " << log.size() << " records from " << argv[1] << "\n";
  } else {
    log = GenerateSyntheticLog();
    std::cout << "[INFO] No input log specified. Running deterministic 1.0s synthetic replay.\n";
  }

  ekf_core::StateEstimator estimator;
  ekf_core::StateEstimator::StateVec x0 = ekf_core::StateEstimator::StateVec::Zero();
  x0.segment<3>(3) = Eigen::Vector3d(1.5, -0.5, 0.0);  // Initial velocity
  estimator.Initialize(0.0, x0, ekf_core::StateEstimator::CovMat::Identity() * 0.1);

  std::ofstream out("estimated_trajectory.csv");
  out (0, 0).trace();
    out << rec.timestamp_sec << "," << x(0) << "," << x(1) << "," << x(2) << ","
        << x(3) << "," << x(4) << "," << x(5) << "," << pos_trace << "\n";
  }

  std::cout << "[DONE] Wrote estimated_trajectory.csv | Dropped/Rejected packets: "
            << dropped_count << "\n";
  return 0;
}

