#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "dima_lio_glim_backend/pose_correction.hpp"

namespace backend = dima_lio_glim_backend;

namespace {

Eigen::Isometry3d Pose(double x, double yaw) {
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation().x() = x;
  pose.linear() =
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return pose;
}

TEST(PoseCorrection, ComputesMapToWorldFromCommonSubmap) {
  const Eigen::Isometry3d optimized = Pose(8.0, 0.2);
  const Eigen::Isometry3d original = Pose(5.0, 0.1);
  const auto correction = backend::ComputeMapToWorld(optimized, original);
  ASSERT_TRUE(correction.has_value());
  const Eigen::Isometry3d expected = optimized * original.inverse();
  EXPECT_TRUE(correction->matrix().isApprox(expected.matrix(), 1e-9));
}

TEST(PoseCorrection, RejectsNonFiniteInput) {
  Eigen::Isometry3d invalid = Eigen::Isometry3d::Identity();
  invalid.translation().x() = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(
      backend::ComputeMapToWorld(Eigen::Isometry3d::Identity(), invalid)
          .has_value());
}

TEST(PoseCorrection, SmoothsTranslationAndRotationOnSE3) {
  backend::PoseCorrectionSmootherConfig config;
  config.time_constant = 1.0;
  backend::PoseCorrectionSmoother smoother(config);

  const auto first = smoother.update(Pose(0.0, 0.0), 0.1);
  ASSERT_TRUE(first.has_value());

  const auto second = smoother.update(Pose(2.0, M_PI / 2.0), 1.0);
  ASSERT_TRUE(second.has_value());
  EXPECT_NEAR(second->translation().x(), 1.0, 1e-9);
  const double yaw = std::atan2(second->linear()(1, 0), second->linear()(0, 0));
  EXPECT_NEAR(yaw, M_PI / 4.0, 1e-9);
}

TEST(PoseCorrection, RejectsImplausibleJumpAndKeepsCurrentValue) {
  backend::PoseCorrectionSmootherConfig config;
  config.max_translation_jump = 1.0;
  backend::PoseCorrectionSmoother smoother(config);
  ASSERT_TRUE(smoother.update(Pose(0.0, 0.0), 0.1).has_value());
  EXPECT_FALSE(smoother.update(Pose(2.0, 0.0), 0.1).has_value());

  const auto next = smoother.update(Pose(0.5, 0.0), 0.5);
  ASSERT_TRUE(next.has_value());
  EXPECT_LT(next->translation().x(), 0.5);
}

} // namespace
