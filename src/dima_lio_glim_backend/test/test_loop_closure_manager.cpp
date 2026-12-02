#include <chrono>
#include <cmath>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <gtsam_points/types/point_cloud_cpu.hpp>

#include "dima_lio_glim_backend/loop_closure_manager.hpp"

namespace backend = dima_lio_glim_backend;

namespace {

std::vector<Eigen::Vector4d> MakeLoopPoints() {
  std::vector<Eigen::Vector4d> points;
  for (int x = -10; x <= 10; ++x) {
    for (int y = -8; y <= 8; ++y) {
      const double z = 0.2 * std::sin(0.5 * x) + 0.3 * std::cos(0.35 * y) +
                       ((3 * x + y) % 7 == 0 ? 1.1 : 0.0);
      points.emplace_back(0.3 * x, 0.3 * y, z, 1.0);
    }
  }
  return points;
}

glim::SubMap::Ptr MakeSubmap(int id, const std::vector<Eigen::Vector4d> &points,
                             const Eigen::Isometry3d &world_pose) {
  auto submap = std::make_shared<glim::SubMap>();
  submap->id = id;
  submap->T_world_origin = world_pose;
  submap->frame = std::make_shared<gtsam_points::PointCloudCPU>(points);
  return submap;
}

TEST(LoopClosureManager, ProducesOnlyVerifiedScanContextLoop) {
  backend::LoopClosureConfig config;
  config.scan_context.exclude_recent = 0;
  config.scan_context.distance_threshold = 0.2;
  config.verification.voxel_leaf_size = 0.2;
  config.verification.max_correspondence_distance = 1.5;
  config.verification.fitness_threshold = 0.05;
  config.verification.min_inlier_ratio = 0.8;
  config.verification.min_points = 100;

  int ready_notifications = 0;
  backend::LoopClosureManager manager(
      config, [&ready_notifications] { ++ready_notifications; });

  const auto candidate_points = MakeLoopPoints();
  Eigen::Isometry3d candidate_T_query = Eigen::Isometry3d::Identity();
  candidate_T_query.linear() =
      Eigen::AngleAxisd(0.15, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  candidate_T_query.translation() = Eigen::Vector3d(0.8, -0.4, 0.1);

  std::vector<Eigen::Vector4d> query_points;
  query_points.reserve(candidate_points.size());
  for (const auto &point : candidate_points) {
    query_points.push_back(candidate_T_query.inverse().matrix() * point);
  }

  manager.enqueue(
      MakeSubmap(0, candidate_points, Eigen::Isometry3d::Identity()));
  manager.enqueue(MakeSubmap(1, query_points, candidate_T_query));
  manager.shutdown();

  const auto loops = manager.takeVerifiedLoops();
  ASSERT_EQ(loops.size(), 1U);
  EXPECT_EQ(loops.front().candidate_id, 0);
  EXPECT_EQ(loops.front().query_id, 1);
  EXPECT_LT(loops.front().fitness, 0.02);
  EXPECT_GT(loops.front().inlier_ratio, 0.9);
  EXPECT_EQ(ready_notifications, 1);

  const auto stats = manager.stats();
  EXPECT_EQ(stats.descriptors, 2U);
  EXPECT_EQ(stats.candidates, 1U);
  EXPECT_EQ(stats.accepted, 1U);
  EXPECT_EQ(stats.rejected, 0U);
}

TEST(LoopClosureManager, TiltedImuReturnsConstraintInOriginalSubmapFrames) {
  backend::LoopClosureConfig config;
  config.scan_context.exclude_recent = 0;
  config.scan_context.distance_threshold = 0.25;
  config.verification.voxel_leaf_size = 0.1;
  config.verification.max_correspondence_distance = 1.5;
  config.verification.fitness_threshold = 0.05;
  config.verification.min_inlier_ratio = 0.8;
  config.verification.min_points = 100;
  backend::LoopClosureManager manager(config);
  Eigen::Isometry3d first = Eigen::Isometry3d::Identity();
  first.linear() = Eigen::AngleAxisd(0.41, Eigen::Vector3d::UnitY()).toRotationMatrix();
  Eigen::Isometry3d last = first;
  last.linear() = (Eigen::AngleAxisd(0.15, Eigen::Vector3d::UnitZ()) *
                   Eigen::AngleAxisd(0.41, Eigen::Vector3d::UnitY()) *
                   Eigen::AngleAxisd(0.07, Eigen::Vector3d::UnitX())).toRotationMatrix();
  last.translation() = Eigen::Vector3d(0.8, -0.4, 0.1);
  std::vector<Eigen::Vector4d> first_points, last_points;
  for (const auto &point : MakeLoopPoints()) {
    first_points.push_back(first.inverse().matrix() * point);
    last_points.push_back(last.inverse().matrix() * point);
  }
  manager.enqueue(MakeSubmap(0, first_points, first));
  manager.enqueue(MakeSubmap(1, last_points, last));
  manager.shutdown();
  const auto loops = manager.takeVerifiedLoops();
  ASSERT_EQ(loops.size(), 1U);
  const Eigen::Isometry3d error = (first.inverse() * last).inverse() *
                                 loops.front().candidate_T_query;
  EXPECT_LT(error.translation().norm(), 0.05);
  EXPECT_LT(Eigen::AngleAxisd(error.linear()).angle(), 0.02);
}

} // namespace
