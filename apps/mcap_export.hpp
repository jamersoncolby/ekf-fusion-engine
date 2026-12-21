#pragma once
/*
  MCAP TRAJECTORY EXPORT (apps only; compiled when CMake option EKF_ENABLE_MCAP=ON)

  Writes poses as JSON-encoded `foxglove.PoseInFrame` messages (frame_id "world"), one
  channel per topic, e.g. /ekf/pose and /groundtruth/pose. Open the .mcap in Foxglove
  Studio: 3D panel shows the poses; Plot panel can plot e.g. /ekf/pose.pose.position.x.
*/

#include <Eigen/Dense>
#include <cstdint>
#include <memory>
#include <string>

namespace ekf_cli {

class McapTrajectoryWriter {
 public:
  McapTrajectoryWriter();
  ~McapTrajectoryWriter();
  McapTrajectoryWriter(const McapTrajectoryWriter&) = delete;
  McapTrajectoryWriter& operator=(const McapTrajectoryWriter&) = delete;

  // Returns false (and prints why) if the file can't be created.
  bool Open(const std::string& path);

  // t_ns: absolute timestamp in nanoseconds (used as MCAP log time and message timestamp).
  void WritePose(const std::string& topic, int64_t t_ns, const Eigen::Vector3d& p_world,
                 const Eigen::Quaterniond& q_world_body);

  void Close();

 private:
  struct Impl;  // hides the mcap headers from everything except mcap_export.cpp
  std::unique_ptr<Impl> impl_;
};

}  // namespace ekf_cli
