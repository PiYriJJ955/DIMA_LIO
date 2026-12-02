#include <cmath>
#include <vector>

#include <gtest/gtest.h>
#include <gtsam_points/types/point_cloud_cpu.hpp>

#include "dima_lio_glim_backend/loop_closure_verifier.hpp"

namespace backend = dima_lio_glim_backend;

namespace {

std::vector<Eigen::Vector4d> MakeStructuredPoints() {
  std::vector<Eigen::Vector4d> points;
  for (int x = -8; x <= 8; ++x) {
    for (int y = -7; y <= 7; ++y) {
      const double px = 0.35 * x;
      const double py = 0.35 * y;
      const double pz = 0.15 * std::sin(0.7 * x) + 0.25 * std::cos(0.4 * y) +
                        ((x + 2 * y) % 5 == 0 ? 0.8 : 0.0);
      points.emplace_back(px, py, pz, 1.0);
    }
  }
  return points;
}

std::vector<Eigen::Vector4d>
TransformPoints(const std::vector<Eigen::Vector4d> &points,
                const Eigen::Isometry3d &transform) {
  std::vector<Eigen::Vector4d> transformed;
  transformed.reserve(points.size());
  for (const auto &point : points) {
    transformed.emplace_back(transform.matrix() * point);
  }
  return transformed;
}

TEST(LoopClosureVerifier, AcceptsGeometricallyConsistentCandidate) {
  const auto candidate_points = MakeStructuredPoints();
  Eigen::Isometry3d candidate_T_query = Eigen::Isometry3d::Identity();
  candidate_T_query.linear() =
      Eigen::AngleAxisd(0.18, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  candidate_T_query.translation() = Eigen::Vector3d(1.2, -0.7, 0.15);

  gtsam_points::PointCloudCPU candidate(candidate_points);
  gtsam_points::PointCloudCPU query(
      TransformPoints(candidate_points, candidate_T_query.inverse()));

  backend::LoopVerificationConfig config;
  config.voxel_leaf_size = 0.2;
  config.max_correspondence_distance = 1.5;
  config.fitness_threshold = 0.05;
  config.min_inlier_ratio = 0.8;
  backend::LoopClosureVerifier verifier(config);

  Eigen::Isometry3d initial = candidate_T_query;
  initial.translation() += Eigen::Vector3d(0.2, -0.1, 0.05);
  const auto result = verifier.verify(query, candidate, initial);

  ASSERT_TRUE(result.accepted) << result.reason;
  EXPECT_LT(result.fitness, 0.02);
  EXPECT_GT(result.inlier_ratio, 0.9);
  EXPECT_LT(
      (result.candidate_T_query.translation() - candidate_T_query.translation())
          .norm(),
      0.08);
  EXPECT_LT(Eigen::AngleAxisd(result.candidate_T_query.linear().transpose() *
                              candidate_T_query.linear())
                .angle(),
            0.03);
}

TEST(LoopClosureVerifier, RejectsInsufficientAndUnrelatedGeometry) {
  const std::vector<Eigen::Vector4d> tiny_points = {
      Eigen::Vector4d(0.0, 0.0, 0.0, 1.0)};
  const auto structured_points = MakeStructuredPoints();
  gtsam_points::PointCloudCPU tiny(tiny_points);
  gtsam_points::PointCloudCPU structured(structured_points);

  backend::LoopVerificationConfig config;
  config.min_points = 50;
  backend::LoopClosureVerifier verifier(config);
  auto result =
      verifier.verify(tiny, structured, Eigen::Isometry3d::Identity());
  EXPECT_FALSE(result.accepted);

  std::vector<Eigen::Vector4d> line_points;
  for (int i = 0; i < 200; ++i) {
    line_points.emplace_back(0.05 * i, 0.0, 4.0, 1.0);
  }
  gtsam_points::PointCloudCPU line(line_points);
  result = verifier.verify(line, structured, Eigen::Isometry3d::Identity());
  EXPECT_FALSE(result.accepted);
}

} // namespace
