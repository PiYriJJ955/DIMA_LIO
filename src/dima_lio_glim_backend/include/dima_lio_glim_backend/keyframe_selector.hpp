#pragma once

#include <cstddef>

#include <Eigen/Geometry>

namespace dima_lio_glim_backend {

enum class KeyframeDecision {
  ACCEPT_FIRST,
  ACCEPT_TRANSLATION,
  ACCEPT_ROTATION,
  ACCEPT_TIMEOUT,
  REJECT_TOO_FEW_POINTS,
  REJECT_LOW_SCORE,
  REJECT_TIME,
  REJECT_INVALID_POSE,
  REJECT_MOTION,
};

struct KeyframeSelectorConfig {
  double min_translation = 0.5;
  double min_rotation_rad = 5.0 * 3.14159265358979323846 / 180.0;
  double max_interval = 2.0;
  std::size_t min_points = 500;
  double min_score = 40.0;
  double min_speed = 0.05;
};

struct KeyframeEvaluation {
  KeyframeDecision decision = KeyframeDecision::REJECT_MOTION;

  bool accepted() const;
};

class KeyframeSelector {
public:
  explicit KeyframeSelector(
      const KeyframeSelectorConfig &config = KeyframeSelectorConfig());

  KeyframeEvaluation evaluate(double stamp, const Eigen::Isometry3d &pose,
                              std::size_t point_count, double tracking_score,
                              double speed);

  void reset();

private:
  KeyframeSelectorConfig config_;
  bool initialized_ = false;
  double last_stamp_ = 0.0;
  Eigen::Isometry3d last_pose_ = Eigen::Isometry3d::Identity();
};

} // namespace dima_lio_glim_backend
