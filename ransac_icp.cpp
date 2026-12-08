#include <Eigen/Dense>
#include <Eigen/SVD>
#include <optional>
#include <random>
#include <vector>

std::optional<Eigen::Isometry3d> EstimateRigidTransformRansac(
    const std::vector<Eigen::Vector3d>& src,
    const std::vector<Eigen::Vector3d>& tgt,
    double inlier_threshold_m,
    int max_iterations) {
  // TODO: Implement 3-point Kabsch SVD + RANSAC + full-inlier refinement
  return std::nullopt;
}


