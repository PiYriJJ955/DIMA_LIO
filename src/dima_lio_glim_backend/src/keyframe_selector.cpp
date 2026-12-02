#include "dima_lio_glim_backend/keyframe_selector.hpp"

#include <cmath>

namespace dima_lio_glim_backend {

namespace {

bool IsAccepted(KeyframeDecision decision) {
  switch (decision) {
  case KeyframeDecision::ACCEPT_FIRST:
  case KeyframeDecision::ACCEPT_TRANSLATION:
  case KeyframeDecision::ACCEPT_ROTATION:
  case KeyframeDecision::ACCEPT_TIMEOUT:
    return true;
  default:
    return false;
  }
}

} // namespace

bool KeyframeEvaluation::accepted() const { return IsAccepted(decision); }

KeyframeSelector::KeyframeSelector(const KeyframeSelectorConfig &config)
    : config_(config) {}

// 先判断帧时间、有效点数、匹配分数和位姿，再使用运动条件。
KeyframeEvaluation KeyframeSelector::evaluate(double stamp,
                                              const Eigen::Isometry3d &pose,
                                              std::size_t point_count,
                                              double tracking_score,
                                              double speed) {
  if (!std::isfinite(stamp) || (initialized_ && stamp <= last_stamp_)) {
    return {KeyframeDecision::REJECT_TIME};
  }
  if (point_count < config_.min_points) {
    return {KeyframeDecision::REJECT_TOO_FEW_POINTS};
  }
  if (!std::isfinite(tracking_score) || tracking_score < config_.min_score) {
    return {KeyframeDecision::REJECT_LOW_SCORE};
  }
  if (!pose.matrix().allFinite()) {
    return {KeyframeDecision::REJECT_INVALID_POSE};
  }

  KeyframeDecision decision = KeyframeDecision::REJECT_MOTION;
  // 首个质量合格的帧直接接收，之后与上次接收的帧比较。
  if (!initialized_) {
    decision = KeyframeDecision::ACCEPT_FIRST;
  } else {
    // 相对变换按前一关键帧坐标表达，平移取模长，旋转取轴角的弧度角。
    const Eigen::Isometry3d delta = last_pose_.inverse() * pose;
    const double translation = delta.translation().norm();
    const double rotation = Eigen::AngleAxisd(delta.linear()).angle();
    const double elapsed = stamp - last_stamp_;

    // 达到位移或旋转门槛即可选入。时间兜底还要求速度足够，避免静止时累积重复帧。
    if (translation >= config_.min_translation) {
      decision = KeyframeDecision::ACCEPT_TRANSLATION;
    } else if (rotation >= config_.min_rotation_rad) {
      decision = KeyframeDecision::ACCEPT_ROTATION;
    } else if (elapsed >= config_.max_interval && std::isfinite(speed) &&
               speed >= config_.min_speed) {
      decision = KeyframeDecision::ACCEPT_TIMEOUT;
    }
  }

  // 仅接受帧时推进比较基准，拒绝的帧不改变累计运动。
  if (IsAccepted(decision)) {
    initialized_ = true;
    last_stamp_ = stamp;
    last_pose_ = pose;
  }
  return {decision};
}

void KeyframeSelector::reset() {
  initialized_ = false;
  last_stamp_ = 0.0;
  last_pose_.setIdentity();
}

} // namespace dima_lio_glim_backend
