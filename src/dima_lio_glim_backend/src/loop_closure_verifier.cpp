#include "dima_lio_glim_backend/loop_closure_verifier.hpp"

#include <cmath>
#include <stdexcept>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>

namespace dima_lio_glim_backend {
namespace {

using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;

// 取有限 XYZ 并按配置降采样，供 PCL 广义 ICP 使用。
Cloud::Ptr ToPclCloud(const gtsam_points::PointCloud &input,
                      double voxel_leaf_size) {
  auto cloud = std::make_shared<Cloud>();
  if (!input.has_points()) {
    return cloud;
  }

  cloud->reserve(input.size());
  for (std::size_t i = 0; i < input.size(); ++i) {
    const auto &point = input.points[i];
    if (!point.head<3>().allFinite()) {
      continue;
    }
    cloud->emplace_back(static_cast<float>(point.x()),
                        static_cast<float>(point.y()),
                        static_cast<float>(point.z()));
  }
  cloud->width = cloud->size();
  cloud->height = 1;
  cloud->is_dense = true;

  if (voxel_leaf_size <= 0.0 || cloud->empty()) {
    return cloud;
  }

  auto filtered = std::make_shared<Cloud>();
  pcl::VoxelGrid<Point> voxel_grid;
  voxel_grid.setLeafSize(voxel_leaf_size, voxel_leaf_size, voxel_leaf_size);
  voxel_grid.setInputCloud(cloud);
  voxel_grid.filter(*filtered);
  return filtered;
}

// 把查询点云用结果变换到候选系，最近邻在阈值内的查询点计作内点。
double InlierRatio(const Cloud::ConstPtr &source, const Cloud::ConstPtr &target,
                   const Eigen::Matrix4f &target_T_source,
                   double max_correspondence_distance) {
  if (source->empty() || target->empty()) {
    return 0.0;
  }

  Cloud aligned;
  pcl::transformPointCloud(*source, aligned, target_T_source);
  pcl::KdTreeFLANN<Point> tree;
  tree.setInputCloud(target);

  const float max_squared = static_cast<float>(max_correspondence_distance *
                                               max_correspondence_distance);
  std::vector<int> index(1);
  std::vector<float> squared_distance(1);
  std::size_t inliers = 0;
  for (const auto &point : aligned) {
    if (tree.nearestKSearch(point, 1, index, squared_distance) == 1 &&
        squared_distance.front() <= max_squared) {
      ++inliers;
    }
  }
  return static_cast<double>(inliers) / static_cast<double>(aligned.size());
}

} // namespace

LoopClosureVerifier::LoopClosureVerifier(const LoopVerificationConfig &config)
    : config_(config) {
  if (config_.voxel_leaf_size < 0.0 ||
      config_.max_correspondence_distance <= 0.0 ||
      config_.max_iterations <= 0 || config_.transformation_epsilon <= 0.0 ||
      config_.fitness_epsilon <= 0.0 || config_.fitness_threshold < 0.0 ||
      config_.min_inlier_ratio < 0.0 || config_.min_inlier_ratio > 1.0 ||
      config_.max_translation_correction < 0.0 ||
      config_.max_rotation_correction_rad < 0.0 || config_.min_points < 3) {
    throw std::invalid_argument("Invalid loop verification configuration");
  }
}

// 验证输入初猜并将查询子图配准到历史候选子图，输出该方向的相对位姿。
LoopVerificationResult LoopClosureVerifier::verify(
    const gtsam_points::PointCloud &query,
    const gtsam_points::PointCloud &candidate,
    const Eigen::Isometry3d &initial_candidate_T_query) const {
  LoopVerificationResult result;
  result.candidate_T_query = initial_candidate_T_query;
  if (!initial_candidate_T_query.matrix().allFinite()) {
    result.reason = "non-finite initial transform";
    return result;
  }

  const auto query_cloud = ToPclCloud(query, config_.voxel_leaf_size);
  const auto candidate_cloud = ToPclCloud(candidate, config_.voxel_leaf_size);
  if (query_cloud->size() < config_.min_points ||
      candidate_cloud->size() < config_.min_points) {
    result.reason = "insufficient points after voxel filtering";
    return result;
  }

  pcl::GeneralizedIterativeClosestPoint<Point, Point> registration;
  registration.setInputSource(query_cloud);
  registration.setInputTarget(candidate_cloud);
  registration.setMaxCorrespondenceDistance(
      config_.max_correspondence_distance);
  registration.setMaximumIterations(config_.max_iterations);
  registration.setTransformationEpsilon(config_.transformation_epsilon);
  registration.setEuclideanFitnessEpsilon(config_.fitness_epsilon);

  Cloud aligned;
  // PCL 从给定变换初值迭代。只有收敛且结果矩阵有限才继续评分。
  registration.align(aligned, initial_candidate_T_query.matrix().cast<float>());
  if (!registration.hasConverged()) {
    result.reason = "GICP did not converge";
    return result;
  }

  const Eigen::Matrix4f final_matrix = registration.getFinalTransformation();
  if (!final_matrix.allFinite()) {
    result.reason = "GICP produced a non-finite transform";
    return result;
  }
  result.candidate_T_query.matrix() = final_matrix.cast<double>();
  result.fitness =
      registration.getFitnessScore(config_.max_correspondence_distance);
  result.inlier_ratio = InlierRatio(query_cloud, candidate_cloud, final_matrix,
                                    config_.max_correspondence_distance);

  const Eigen::Isometry3d correction =
      result.candidate_T_query * initial_candidate_T_query.inverse();
  const double translation_correction = correction.translation().norm();
  const double rotation_correction =
      Eigen::AngleAxisd(correction.linear()).angle();

  // 依次检查适配度、内点率以及相对初猜的平移与角度修正幅度。
  if (!std::isfinite(result.fitness) ||
      result.fitness > config_.fitness_threshold) {
    result.reason = "fitness threshold exceeded";
    return result;
  }
  // 即使适配度较低，也需要有足够比例的查询点得到几何支持。
  if (result.inlier_ratio < config_.min_inlier_ratio) {
    result.reason = "inlier ratio below threshold";
    return result;
  }
  if (translation_correction > config_.max_translation_correction ||
      rotation_correction > config_.max_rotation_correction_rad) {
    result.reason = "registration correction exceeds safety gate";
    return result;
  }

  result.accepted = true;
  result.reason = "accepted";
  return result;
}

} // namespace dima_lio_glim_backend
