#include <cmath>
#include <limits>
#include <string>

#include <gtest/gtest.h>
#include <pcl_conversions/pcl_conversions.h>

#include "dima_lio_glim_backend/glim_frame_adapter.hpp"

namespace backend = dima_lio_glim_backend;

namespace {

dima_lio::msg::BackendFrame MakeMessage(bool include_invalid_point = true) {
  dima_lio::msg::BackendFrame message;
  message.header.stamp.sec = 12;
  message.header.stamp.nanosec = 250000000;
  message.header.frame_id = "imu";
  message.frame_id = 42;
  message.pose.position.x = 1.0;
  message.pose.position.y = 2.0;
  message.pose.position.z = 3.0;
  message.pose.orientation.w = 1.0;
  message.velocity.x = 0.5;
  message.velocity.y = -0.25;

  pcl::PointCloud<pcl::PointXYZI> cloud;
  for (int i = 0; i < 16; ++i) {
    pcl::PointXYZI point;
    point.x = static_cast<float>(i % 4);
    point.y = static_cast<float>(i / 4);
    point.z = 0.1f * static_cast<float>((i * 3) % 5);
    point.intensity = static_cast<float>(i);
    cloud.push_back(point);
  }
  if (include_invalid_point) {
    pcl::PointXYZI invalid;
    invalid.x = std::numeric_limits<float>::quiet_NaN();
    invalid.y = 0.0f;
    invalid.z = 0.0f;
    cloud.push_back(invalid);
  }
  pcl::toROSMsg(cloud, message.cloud);
  message.cloud.header = message.header;
  return message;
}

TEST(GlimFrameAdapter, ConvertsSynchronizedImuFrameAndFiltersInvalidPoints) {
  backend::GlimFrameAdapterConfig config;
  config.min_points = 10;
  config.covariance_neighbors = 5;

  std::string error;
  const auto conversion =
      backend::ConvertBackendFrame(MakeMessage(), config, &error);
  ASSERT_TRUE(conversion.has_value()) << error;
  ASSERT_TRUE(conversion->frame);
  EXPECT_EQ(conversion->rejected_points, 1U);
  EXPECT_EQ(conversion->frame->id, 42);
  EXPECT_NEAR(conversion->frame->stamp, 12.25, 1e-9);
  EXPECT_EQ(conversion->frame->frame_id, glim::FrameID::IMU);
  EXPECT_EQ(conversion->frame->frame->size(), 16U);
  EXPECT_TRUE(conversion->frame->frame->has_covs());
  EXPECT_TRUE(conversion->frame->frame->has_intensities());
  EXPECT_NEAR(conversion->frame->T_world_imu.translation().x(), 1.0, 1e-9);
  EXPECT_NEAR(conversion->frame->v_world_imu.x(), 0.5, 1e-9);
}

TEST(GlimFrameAdapter, RejectsInvalidPoseAndSmallCloud) {
  backend::GlimFrameAdapterConfig config;
  config.min_points = 20;

  std::string error;
  EXPECT_FALSE(backend::ConvertBackendFrame(MakeMessage(false), config, &error)
                   .has_value());
  EXPECT_NE(error.find("too few"), std::string::npos);

  auto invalid_pose = MakeMessage(false);
  invalid_pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  config.min_points = 10;
  EXPECT_FALSE(
      backend::ConvertBackendFrame(invalid_pose, config, &error).has_value());
  EXPECT_NE(error.find("pose"), std::string::npos);
}

TEST(GlimFrameAdapter, RejectsMismatchedFrameAndTimestamp) {
  backend::GlimFrameAdapterConfig config;
  config.min_points = 10;
  std::string error;

  auto wrong_frame = MakeMessage(false);
  wrong_frame.cloud.header.frame_id = "world";
  EXPECT_FALSE(
      backend::ConvertBackendFrame(wrong_frame, config, &error).has_value());
  EXPECT_NE(error.find("frame"), std::string::npos);

  auto wrong_stamp = MakeMessage(false);
  wrong_stamp.cloud.header.stamp.nanosec += 1;
  EXPECT_FALSE(
      backend::ConvertBackendFrame(wrong_stamp, config, &error).has_value());
  EXPECT_NE(error.find("timestamp"), std::string::npos);
}

} // namespace
