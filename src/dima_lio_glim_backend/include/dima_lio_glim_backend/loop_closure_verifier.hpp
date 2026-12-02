#pragma once

#include <cstddef>
#include <limits>
#include <string>

#include <Eigen/Geometry>
#include <gtsam_points/types/point_cloud.hpp>

namespace dima_lio_glim_backend {

struct LoopVerificationConfig {
  double voxel_leaf_size = 0.5;
  double max_correspondence_distance = 2.0;
  int max_iterations = 64;
  double transformation_epsilon = 1e-5;
  double fitness_epsilon = 1e-5;
  double fitness_threshold = 0.35;
  double min_inlier_ratio = 0.35;
  double max_translation_correction = 8.0;
  double max_rotation_correction_rad = 0.7853981633974483;
  std::size_t min_points = 100;
};

struct LoopVerificationResult {
  bool accepted = false;
  Eigen::Isometry3d candidate_T_query = Eigen::Isometry3d::Identity();
  double fitness = std::numeric_limits<double>::infinity();
  double inlier_ratio = 0.0;
  std::string reason;
};

class LoopClosureVerifier {
public:
  explicit LoopClosureVerifier(
      const LoopVerificationConfig &config = LoopVerificationConfig());

  LoopVerificationResult
  verify(const gtsam_points::PointCloud &query,
         const gtsam_points::PointCloud &candidate,
         const Eigen::Isometry3d &initial_candidate_T_query) const;

private:
  LoopVerificationConfig config_;
};

} // namespace dima_lio_glim_backend
