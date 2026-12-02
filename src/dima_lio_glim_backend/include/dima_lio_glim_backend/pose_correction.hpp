#pragma once

#include <optional>

#include <Eigen/Geometry>

namespace dima_lio_glim_backend {

bool IsFiniteTransform(const Eigen::Isometry3d &transform);

std::optional<Eigen::Isometry3d>
ComputeMapToWorld(const Eigen::Isometry3d &optimized_map_to_submap,
                  const Eigen::Isometry3d &original_world_to_submap);

struct PoseCorrectionSmootherConfig {
  double time_constant = 0.5;
  double max_translation_jump = 10.0;
  double max_rotation_jump_rad = 1.5707963267948966;
};

class PoseCorrectionSmoother {
public:
  explicit PoseCorrectionSmoother(const PoseCorrectionSmootherConfig &config =
                                      PoseCorrectionSmootherConfig());

  std::optional<Eigen::Isometry3d> update(const Eigen::Isometry3d &target,
                                          double dt);

  void reset();

private:
  PoseCorrectionSmootherConfig config_;
  std::optional<Eigen::Isometry3d> current_;
};

} // namespace dima_lio_glim_backend
