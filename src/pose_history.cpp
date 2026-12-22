#include "ekf_core/pose_history.hpp"

#include <cmath>

namespace ekf_core {

Status PoseHistory::Push(const StampedPose& pose) {
  // --> check-1 <--  reject non-finite: timestamp, p_world, and the quaternion's coeffs()
  if (!std::isfinite(pose.timestamp_sec) || !pose.p_world.allFinite() ||
      !pose.q_world_body.coeffs().allFinite()) {
    return Status::kInvalidMeasurement;
  }
  // --> check-2 <--  if not empty, reject pose.timestamp_sec <= newest timestamp
  if (!empty()) {
    const std::size_t newest = (head_ + kCapacity - 1) % kCapacity;
    if (pose.timestamp_sec <= buffer_[newest].timestamp_sec) {
      return Status::kOutOfOrderTimestamp;
    }
  }

  // write at head_, advance head_ with wraparound, grow size_ up to kCapacity
  buffer_[head_] = pose;            //- write
  head_ = (head_ + 1) % kCapacity;  //- advance
  if (size_ < kCapacity) {
    ++size_;
  }
  return Status::kOk;
}

const StampedPose& PoseHistory::At(std::size_t i) const {
  const std::size_t oldest = (head_ + kCapacity - size_) % kCapacity;
  return buffer_[(oldest + i) % kCapacity];
}

std::optional<StampedPose> PoseHistory::Query(double t) const {
  if (empty() || !std::isfinite(t)) {
    return std::nullopt;
  }
  if (t < At(0).timestamp_sec || t > At(size_ - 1).timestamp_sec) {
    return std::nullopt;
  }

  std::size_t lo = 0, hi = size_ - 1;
  while (lo < hi) {
    const std::size_t mid = (lo + hi) / 2;
    if (At(mid).timestamp_sec < t) {
      lo = mid + 1;
    } else {
      hi = mid;
    }
  }
  // now At(lo) is the first pose at or after t

  if (At(lo).timestamp_sec == t) {
    return At(lo);  // exact hit (also covers t == oldest)
  }

  //- interpolate
  const StampedPose& a = At(lo - 1);  // bracket: a before t, b after
  const StampedPose& b = At(lo);

  const double alpha = (t - a.timestamp_sec) / (b.timestamp_sec - a.timestamp_sec);
  const Eigen::Vector3d p_world = a.p_world + alpha * (b.p_world - a.p_world);
  const Eigen::Quaterniond q_world_body = a.q_world_body.slerp(alpha, b.q_world_body);

  return StampedPose{t, p_world, q_world_body};
}

std::size_t PoseHistory::size() const { return size_; }
bool PoseHistory::empty() const { return size_ == 0; }

}  // namespace ekf_core