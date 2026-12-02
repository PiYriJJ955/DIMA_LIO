#include "dima_lio_glim_backend/pose_correction.hpp"

#include <algorithm>
#include <cmath>

namespace dima_lio_glim_backend {

bool IsFiniteTransform(const Eigen::Isometry3d &transform) {
  if (!transform.matrix().allFinite()) {
    return false;
  }
  const Eigen::Matrix3d rotation = transform.linear();
  return rotation.transpose().isApprox(rotation.inverse(), 1e-6) &&
         std::abs(rotation.determinant() - 1.0) < 1e-6;
}

std::optional<Eigen::Isometry3d>
// T_map_world = T_map_submap * inverse(T_world_submap)。输入及结果都要是有效刚体变换。
ComputeMapToWorld(const Eigen::Isometry3d &optimized_map_to_submap,
                  const Eigen::Isometry3d &original_world_to_submap) {
  if (!IsFiniteTransform(optimized_map_to_submap) ||
      !IsFiniteTransform(original_world_to_submap)) {
    return std::nullopt;
  }

  const Eigen::Isometry3d correction =
      optimized_map_to_submap * original_world_to_submap.inverse();
  if (!IsFiniteTransform(correction)) {
    return std::nullopt;
  }
  return correction;
}

PoseCorrectionSmoother::PoseCorrectionSmoother(
    const PoseCorrectionSmootherConfig &config)
    : config_(config) {}

std::optional<Eigen::Isometry3d>
// 首次直接设为目标。之后先用相对位姿检查跳变量，再按实际间隔平滑。
PoseCorrectionSmoother::update(const Eigen::Isometry3d &target, double dt) {
  if (!IsFiniteTransform(target) || !std::isfinite(dt) || dt < 0.0) {
    return std::nullopt;
  }

  if (!current_) {
    current_ = target;
    return current_;
  }

  const Eigen::Isometry3d delta = current_->inverse() * target;
  const double translation_jump = delta.translation().norm();
  const double rotation_jump = Eigen::AngleAxisd(delta.linear()).angle();
  if (translation_jump > config_.max_translation_jump ||
      rotation_jump > config_.max_rotation_jump_rad) {
    return std::nullopt;
  }

  // 用时间常数确定平滑比例。平移线性插值，旋转做四元数球面插值。
  const double alpha =
      config_.time_constant <= 0.0
          ? 1.0
          : std::clamp(dt / (config_.time_constant + dt), 0.0, 1.0);
  Eigen::Quaterniond current_rotation(current_->linear());
  Eigen::Quaterniond target_rotation(target.linear());

  Eigen::Isometry3d smoothed = Eigen::Isometry3d::Identity();
  smoothed.translation() =
      (1.0 - alpha) * current_->translation() + alpha * target.translation();
  smoothed.linear() = current_rotation.slerp(alpha, target_rotation)
                          .normalized()
                          .toRotationMatrix();

  if (!IsFiniteTransform(smoothed)) {
    return std::nullopt;
  }
  current_ = smoothed;
  return current_;
}

void PoseCorrectionSmoother::reset() { current_.reset(); }

} // namespace dima_lio_glim_backend
