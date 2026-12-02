#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "dima_lio_glim_backend/keyframe_selector.hpp"

namespace backend = dima_lio_glim_backend;

namespace {

Eigen::Isometry3d Pose(double x, double yaw = 0.0) {
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation().x() = x;
  pose.linear() =
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return pose;
}

TEST(KeyframeSelector, AcceptsFirstValidFrame) {
  backend::KeyframeSelector selector;
  const auto result = selector.evaluate(1.0, Pose(0.0), 1000, 90.0, 0.0);
  EXPECT_TRUE(result.accepted());
  EXPECT_EQ(result.decision, backend::KeyframeDecision::ACCEPT_FIRST);
}

TEST(KeyframeSelector, AcceptsTranslationRotationAndMovingTimeout) {
  backend::KeyframeSelector selector;
  ASSERT_TRUE(selector.evaluate(1.0, Pose(0.0), 1000, 90.0, 0.0).accepted());

  auto translation = selector.evaluate(1.1, Pose(0.51), 1000, 90.0, 1.0);
  EXPECT_EQ(translation.decision,
            backend::KeyframeDecision::ACCEPT_TRANSLATION);

  auto rotation =
      selector.evaluate(1.2, Pose(0.51, 6.0 * M_PI / 180.0), 1000, 90.0, 0.2);
  EXPECT_EQ(rotation.decision, backend::KeyframeDecision::ACCEPT_ROTATION);

  auto timeout =
      selector.evaluate(3.3, Pose(0.52, 6.0 * M_PI / 180.0), 1000, 90.0, 0.1);
  EXPECT_EQ(timeout.decision, backend::KeyframeDecision::ACCEPT_TIMEOUT);
}

TEST(KeyframeSelector, RejectsBadInputWithoutAdvancingReference) {
  backend::KeyframeSelector selector;
  ASSERT_TRUE(selector.evaluate(1.0, Pose(0.0), 1000, 90.0, 0.0).accepted());

  EXPECT_EQ(selector.evaluate(1.1, Pose(1.0), 10, 90.0, 1.0).decision,
            backend::KeyframeDecision::REJECT_TOO_FEW_POINTS);
  EXPECT_EQ(selector.evaluate(1.2, Pose(1.0), 1000, 10.0, 1.0).decision,
            backend::KeyframeDecision::REJECT_LOW_SCORE);
  EXPECT_EQ(selector.evaluate(0.9, Pose(1.0), 1000, 90.0, 1.0).decision,
            backend::KeyframeDecision::REJECT_TIME);

  Eigen::Isometry3d invalid = Pose(1.0);
  invalid.translation().x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(selector.evaluate(1.3, invalid, 1000, 90.0, 1.0).decision,
            backend::KeyframeDecision::REJECT_INVALID_POSE);

  const auto valid = selector.evaluate(1.4, Pose(0.6), 1000, 90.0, 1.0);
  EXPECT_EQ(valid.decision, backend::KeyframeDecision::ACCEPT_TRANSLATION);
}

TEST(KeyframeSelector, DoesNotTimeoutWhileStationary) {
  backend::KeyframeSelector selector;
  ASSERT_TRUE(selector.evaluate(1.0, Pose(0.0), 1000, 90.0, 0.0).accepted());
  const auto result = selector.evaluate(5.0, Pose(0.01), 1000, 90.0, 0.0);
  EXPECT_FALSE(result.accepted());
  EXPECT_EQ(result.decision, backend::KeyframeDecision::REJECT_MOTION);
}

} // namespace
