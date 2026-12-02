#include <chrono>
#include <filesystem>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <gtsam_points/features/covariance_estimation.hpp>
#include <gtsam_points/types/point_cloud_cpu.hpp>

#include "dima_lio_glim_backend/backend_pipeline.hpp"

namespace backend = dima_lio_glim_backend;

namespace {

glim::EstimationFrame::Ptr MakeFrame(long id, double x) {
  std::vector<Eigen::Vector4d> points;
  for (int ix = -5; ix <= 5; ++ix) {
    for (int iy = -5; iy <= 5; ++iy) {
      points.emplace_back(0.2 * ix, 0.2 * iy, 0.02 * (ix + iy), 1.0);
    }
  }
  auto cloud = std::make_shared<gtsam_points::PointCloudCPU>(points);
  cloud->add_covs(gtsam_points::estimate_covariances(points, 5, 1));

  auto frame = std::make_shared<glim::EstimationFrame>();
  frame->id = id;
  frame->stamp = 1.0 + 0.1 * id;
  frame->T_lidar_imu = Eigen::Isometry3d::Identity();
  frame->frame_id = glim::FrameID::IMU;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation().x() = x;
  frame->set_T_world_sensor(glim::FrameID::IMU, pose);
  frame->v_world_imu = Eigen::Vector3d(1.0, 0.0, 0.0);
  frame->imu_bias.setZero();
  frame->frame = cloud;
  return frame;
}

TEST(BackendPipeline, CreatesAndOptimizesPassthroughSubmap) {
  backend::BackendPipelineConfig config;
  config.glim_config_dir = TEST_GLIM_CONFIG_DIR;
  config.max_num_keyframes = 4;
  config.max_num_voxels = 100000;
  config.enable_loop_closure = true;
  config.loop_closure.scan_context.exclude_recent = 0;
  config.loop_closure.scan_context.distance_threshold = 0.2;
  config.loop_closure.verification.voxel_leaf_size = 0.1;
  config.loop_closure.verification.min_points = 80;
  config.loop_closure.verification.fitness_threshold = 0.1;
  config.loop_closure.verification.min_inlier_ratio = 0.7;
  backend::BackendPipeline pipeline(config);

  for (int i = 0; i < 5; ++i) {
    pipeline.insertFrame(MakeFrame(i, 0.6 * i));
  }

  for (int retry = 0; retry < 100 && pipeline.submapCount() == 0; ++retry) {
    pipeline.pump();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  pipeline.shutdown();

  const auto submaps = pipeline.optimizedSubmaps();
  ASSERT_FALSE(submaps.empty());
  EXPECT_EQ(submaps.front().id, 0);
  EXPECT_TRUE(submaps.front().cloud);
  EXPECT_TRUE(submaps.front().optimized_map_pose.matrix().allFinite());
  EXPECT_TRUE(submaps.front().original_world_pose.matrix().allFinite());
  EXPECT_GE(pipeline.injectedLoopCount(), 1U);

  const auto save_path =
      std::filesystem::temp_directory_path() /
      ("dima_lio_glim_backend_test_" +
       std::to_string(
           std::chrono::steady_clock::now().time_since_epoch().count()));
  pipeline.save(save_path.string());
  EXPECT_TRUE(std::filesystem::exists(save_path / "graph.bin"));
  EXPECT_TRUE(std::filesystem::exists(save_path / "values.bin"));
  EXPECT_TRUE(std::filesystem::exists(save_path / "graph.txt"));
  std::filesystem::remove_all(save_path);
}

TEST(BackendPipeline, VerifiedRevisitsCorrectAccumulatedOdometryDrift) {
  backend::BackendPipelineConfig config;
  config.glim_config_dir = TEST_GLIM_CONFIG_DIR;
  config.max_num_keyframes = 1;
  config.max_num_voxels = 100000;
  config.enable_loop_closure = true;
  config.loop_closure.scan_context.exclude_recent = 1;
  config.loop_closure.scan_context.distance_threshold = 0.2;
  config.loop_closure.verification.voxel_leaf_size = 0.1;
  config.loop_closure.verification.min_points = 80;
  config.loop_closure.verification.fitness_threshold = 0.1;
  config.loop_closure.verification.min_inlier_ratio = 0.7;
  backend::BackendPipeline pipeline(config);
  for (int i = 0; i < 6; ++i) {
    pipeline.insertFrame(MakeFrame(i, 0.2 * i));
  }
  for (int retry = 0; retry < 100 && pipeline.submapCount() < 6; ++retry) {
    pipeline.pump();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  pipeline.shutdown();
  const auto maps = pipeline.optimizedSubmaps();
  ASSERT_EQ(maps.size(), 6U);
  ASSERT_GE(pipeline.injectedLoopCount(), 1U);
  const double original = (maps.back().original_world_pose.translation() -
                           maps.front().original_world_pose.translation()).norm();
  const double optimized = (maps.back().optimized_map_pose.translation() -
                            maps.front().optimized_map_pose.translation()).norm();
  // The regular grid has locally ambiguous GICP correspondences. Require a
  // material correction; the old 1-mm chain barely moved at all.
  EXPECT_LT(optimized, original * 0.8);
}

} // namespace
