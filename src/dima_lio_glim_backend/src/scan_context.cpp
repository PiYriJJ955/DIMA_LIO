#include "dima_lio_glim_backend/scan_context.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace dima_lio_glim_backend {

ScanContextDatabase::ScanContextDatabase(const ScanContextConfig &config)
    : config_(config) {
  if (config_.num_rings <= 0 || config_.num_sectors <= 0 ||
      config_.max_radius <= 0.0 || config_.exclude_recent < 0 ||
      config_.num_candidates <= 0 || config_.search_ratio < 0.0 ||
      config_.search_ratio > 1.0 || config_.distance_threshold < 0.0 ||
      config_.distance_threshold > 2.0) {
    throw std::invalid_argument("Invalid Scan Context configuration");
  }
}

// 按半径和方位把点云分成环与扇区，矩阵记录每格最高点，作为子图的几何描述。
ScanContextDescriptor ScanContextDatabase::makeDescriptor(
    const gtsam_points::PointCloud &cloud) const {
  Eigen::MatrixXd context =
      Eigen::MatrixXd::Constant(config_.num_rings, config_.num_sectors,
                                -std::numeric_limits<double>::infinity());

  if (cloud.has_points()) {
    constexpr double kTwoPi = 2.0 * std::numbers::pi;
    for (std::size_t i = 0; i < cloud.size(); ++i) {
      const Eigen::Vector4d &point = cloud.points[i];
      if (!point.head<3>().allFinite()) {
        continue;
      }

      // 只考虑检索半径内的有限点。用 hypot 和 atan2 将 XY 换成极坐标。
      const double radius = std::hypot(point.x(), point.y());
      if (radius >= config_.max_radius) {
        continue;
      }

      double angle = std::atan2(point.y(), point.x());
      if (angle < 0.0) {
        angle += kTwoPi;
      }

      const int ring = std::clamp(
          static_cast<int>(radius / config_.max_radius * config_.num_rings), 0,
          config_.num_rings - 1);
      const int sector =
          std::clamp(static_cast<int>(angle / kTwoPi * config_.num_sectors), 0,
                     config_.num_sectors - 1);
      context(ring, sector) =
          std::max(context(ring, sector), point.z() + config_.lidar_height);
    }
  }

  context = context.unaryExpr(
      [](double value) { return std::isfinite(value) ? value : 0.0; });

  ScanContextDescriptor descriptor;
  descriptor.context = std::move(context);
  descriptor.ring_key = descriptor.context.rowwise().mean();
  return descriptor;
}

int ScanContextDatabase::add(const gtsam_points::PointCloud &cloud) {
  descriptors_.push_back(makeDescriptor(cloud));
  return static_cast<int>(descriptors_.size()) - 1;
}

// 以刚加入的子图为查询，排除最近的历史帧，避免把相邻子图当成回环。
std::optional<ScanContextMatch> ScanContextDatabase::detectLatest() const {
  if (descriptors_.empty()) {
    return std::nullopt;
  }

  const int query_index = static_cast<int>(descriptors_.size()) - 1;
  const int eligible_count = query_index - config_.exclude_recent;
  if (eligible_count <= 0) {
    return std::nullopt;
  }

  std::vector<std::pair<double, int>> ring_candidates;
  ring_candidates.reserve(eligible_count);
  const auto &query = descriptors_[query_index];
  for (int candidate = 0; candidate < eligible_count; ++candidate) {
    const double distance =
        (query.ring_key - descriptors_[candidate].ring_key).squaredNorm();
    ring_candidates.emplace_back(distance, candidate);
  }
  const int candidate_count = std::min(config_.num_candidates, eligible_count);
  std::partial_sort(ring_candidates.begin(),
                    ring_candidates.begin() + candidate_count,
                    ring_candidates.end());

  ScanContextMatch best;
  best.query_index = query_index;
  for (int i = 0; i < candidate_count; ++i) {
    const int candidate = ring_candidates[i].second;
    // C++ 结构化绑定拆开距离和循环偏移。扇区偏移可以换算成航向差。
    const auto [distance, shift] =
        alignedDistance(query.context, descriptors_[candidate].context);
    if (distance >= best.distance) {
      continue;
    }

    int signed_shift = shift;
    if (signed_shift > config_.num_sectors / 2) {
      signed_shift -= config_.num_sectors;
    }
    best.candidate_index = candidate;
    best.distance = distance;
    best.yaw_rad = signed_shift * 2.0 * std::numbers::pi /
                   static_cast<double>(config_.num_sectors);
  }

  if (best.candidate_index < 0 || best.distance > config_.distance_threshold) {
    return std::nullopt;
  }
  return best;
}

std::size_t ScanContextDatabase::size() const { return descriptors_.size(); }

const ScanContextDescriptor &ScanContextDatabase::descriptor(int index) const {
  if (index < 0 || index >= static_cast<int>(descriptors_.size())) {
    throw std::out_of_range("Scan Context descriptor index out of range");
  }
  return descriptors_[index];
}

std::pair<double, int>
// 先用扇区统计找粗略列偏移，再在附近评估描述矩阵对齐后的距离。
ScanContextDatabase::alignedDistance(const Eigen::MatrixXd &query,
                                     const Eigen::MatrixXd &candidate) const {
  const Eigen::RowVectorXd query_sector_key = query.colwise().mean();
  const Eigen::RowVectorXd candidate_sector_key = candidate.colwise().mean();

  int coarse_shift = 0;
  double coarse_distance = std::numeric_limits<double>::infinity();
  for (int shift = 0; shift < config_.num_sectors; ++shift) {
    const auto shifted = circularShift(candidate_sector_key, shift);
    const double distance = (query_sector_key - shifted).squaredNorm();
    if (distance < coarse_distance) {
      coarse_distance = distance;
      coarse_shift = shift;
    }
  }

  const int search_radius = static_cast<int>(
      std::round(0.5 * config_.search_ratio * config_.num_sectors));
  int best_shift = coarse_shift;
  double best_distance = std::numeric_limits<double>::infinity();
  for (int offset = -search_radius; offset <= search_radius; ++offset) {
    const int shift =
        (coarse_shift + offset + config_.num_sectors) % config_.num_sectors;
    const double distance =
        directDistance(query, circularShift(candidate, shift));
    if (distance < best_distance) {
      best_distance = distance;
      best_shift = shift;
    }
  }
  return {best_distance, best_shift};
}

// 比较有数据的扇区列。把列向量余弦相似度取平均，再转换为距离。
double ScanContextDatabase::directDistance(const Eigen::MatrixXd &lhs,
                                           const Eigen::MatrixXd &rhs) {
  double similarity = 0.0;
  int valid_sectors = 0;
  for (Eigen::Index column = 0; column < lhs.cols(); ++column) {
    const double lhs_norm = lhs.col(column).norm();
    const double rhs_norm = rhs.col(column).norm();
    if (lhs_norm <= 1e-12 || rhs_norm <= 1e-12) {
      continue;
    }
    similarity += lhs.col(column).dot(rhs.col(column)) / (lhs_norm * rhs_norm);
    ++valid_sectors;
  }
  return valid_sectors == 0 ? 1.0 : 1.0 - similarity / valid_sectors;
}

Eigen::MatrixXd
// 按角度循环移动描述矩阵的列，越过最后一个扇区会绕回开头。
ScanContextDatabase::circularShift(const Eigen::MatrixXd &matrix, int shift) {
  Eigen::MatrixXd shifted(matrix.rows(), matrix.cols());
  for (Eigen::Index column = 0; column < matrix.cols(); ++column) {
    const Eigen::Index destination = (column + shift) % matrix.cols();
    shifted.col(destination) = matrix.col(column);
  }
  return shifted;
}

} // namespace dima_lio_glim_backend
