#include <cmath>
#include <vector>

#include <gtest/gtest.h>
#include <gtsam_points/types/point_cloud_cpu.hpp>

#include "dima_lio_glim_backend/scan_context.hpp"

namespace backend = dima_lio_glim_backend;

namespace {

gtsam_points::PointCloudCPU MakeAsymmetricCloud(double yaw_rad = 0.0,
                                                double z_offset = 0.0) {
  std::vector<Eigen::Vector4d> points;
  const Eigen::Rotation2Dd rotation(yaw_rad);
  for (int ray = 0; ray < 4; ++ray) {
    const double angle = (0.22 + 0.61 * ray);
    const Eigen::Vector2d direction(std::cos(angle), std::sin(angle));
    for (int step = 2; step < 12 + ray * 2; ++step) {
      const Eigen::Vector2d xy = rotation * (0.7 * step * direction);
      points.emplace_back(xy.x(), xy.y(), z_offset + 0.15 * ray + 0.03 * step,
                          1.0);
    }
  }
  return gtsam_points::PointCloudCPU(points);
}

gtsam_points::PointCloudCPU MakeDistantCloud() {
  std::vector<Eigen::Vector4d> points;
  for (int sector = 0; sector < 18; ++sector) {
    const double angle = sector * 2.0 * M_PI / 18.0;
    for (int step = 0; step < 5; ++step) {
      const double radius = 58.0 + 0.5 * step;
      points.emplace_back(radius * std::cos(angle), radius * std::sin(angle),
                          0.1 * step, 1.0);
    }
  }
  return gtsam_points::PointCloudCPU(points);
}

TEST(ScanContext, BuildsFinitePolarDescriptor) {
  backend::ScanContextConfig config;
  config.num_rings = 10;
  config.num_sectors = 36;
  config.max_radius = 20.0;
  backend::ScanContextDatabase database(config);

  const auto cloud = MakeAsymmetricCloud();
  const auto descriptor = database.makeDescriptor(cloud);

  EXPECT_EQ(descriptor.context.rows(), 10);
  EXPECT_EQ(descriptor.context.cols(), 36);
  EXPECT_EQ(descriptor.ring_key.size(), 10);
  EXPECT_TRUE(descriptor.context.allFinite());
  EXPECT_GT(descriptor.context.maxCoeff(), 2.0);
}

TEST(ScanContext, DetectsRotatedPlaceAndYawAfterRecentExclusion) {
  backend::ScanContextConfig config;
  config.exclude_recent = 1;
  config.num_candidates = 3;
  config.distance_threshold = 0.15;
  backend::ScanContextDatabase database(config);

  database.add(MakeAsymmetricCloud());
  database.add(MakeAsymmetricCloud(0.0, 5.0));
  constexpr double kYaw = M_PI / 6.0;
  database.add(MakeAsymmetricCloud(kYaw));

  const auto match = database.detectLatest();
  ASSERT_TRUE(match);
  EXPECT_EQ(match->query_index, 2);
  EXPECT_EQ(match->candidate_index, 0);
  EXPECT_LT(match->distance, 0.05);
  EXPECT_NEAR(match->yaw_rad, kYaw, 2.0 * M_PI / 60.0);
}

TEST(ScanContext, RejectsWhenOnlyRecentOrDissimilarPlacesExist) {
  backend::ScanContextConfig config;
  config.exclude_recent = 1;
  config.distance_threshold = 0.05;
  backend::ScanContextDatabase database(config);

  database.add(MakeAsymmetricCloud());
  database.add(MakeAsymmetricCloud(0.2));
  EXPECT_FALSE(database.detectLatest());

  database.add(MakeDistantCloud());
  EXPECT_FALSE(database.detectLatest());
}

} // namespace
