#pragma once

#include <Eigen/Dense>
#include <array>
#include <cstddef>
#include <optional>

#include "ekf_core/state_estimator.hpp"  // for Status

namespace ekf_core {

struct StampedPose {
  double timestamp_sec{0.0};
  Eigen::Vector3d p_world{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond q_world_body{Eigen::Quaterniond::Identity()};
};

class PoseHistory {
 public:
  static constexpr std::size_t kCapacity = 512;

  [[nodiscard]] Status Push(const StampedPose& pose);
  [[nodiscard]] std::optional<StampedPose> Query(double t) const;
  std::size_t size() const;
  bool empty() const;

 private:
  std::array<StampedPose, kCapacity> buffer_;
  std::size_t head_{0};
  std::size_t size_{0};
  const StampedPose& At(std::size_t i) const;  // i = 0 is the oldest
};

}  // namespace ekf_core