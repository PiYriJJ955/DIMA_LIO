#pragma once

#include <limits>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <gtsam_points/types/point_cloud.hpp>

namespace dima_lio_glim_backend {

struct ScanContextConfig {
  int num_rings = 20;
  int num_sectors = 60;
  double max_radius = 80.0;
  double lidar_height = 2.0;
  int exclude_recent = 10;
  int num_candidates = 5;
  double search_ratio = 0.1;
  double distance_threshold = 0.2;
};

struct ScanContextDescriptor {
  Eigen::MatrixXd context;
  Eigen::VectorXd ring_key;
};

struct ScanContextMatch {
  int query_index = -1;
  int candidate_index = -1;
  double distance = std::numeric_limits<double>::infinity();
  double yaw_rad = 0.0;
};

class ScanContextDatabase {
public:
  explicit ScanContextDatabase(
      const ScanContextConfig &config = ScanContextConfig());

  ScanContextDescriptor
  makeDescriptor(const gtsam_points::PointCloud &cloud) const;
  int add(const gtsam_points::PointCloud &cloud);
  std::optional<ScanContextMatch> detectLatest() const;

  std::size_t size() const;
  const ScanContextDescriptor &descriptor(int index) const;

private:
  std::pair<double, int>
  alignedDistance(const Eigen::MatrixXd &query,
                  const Eigen::MatrixXd &candidate) const;
  static double directDistance(const Eigen::MatrixXd &lhs,
                               const Eigen::MatrixXd &rhs);
  static Eigen::MatrixXd circularShift(const Eigen::MatrixXd &matrix,
                                       int shift);

  ScanContextConfig config_;
  std::vector<ScanContextDescriptor> descriptors_;
};

} // namespace dima_lio_glim_backend
