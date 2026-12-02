#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Geometry>
#include <glim/mapping/sub_map.hpp>
#include <glim/odometry/estimation_frame.hpp>

#include "dima_lio_glim_backend/loop_closure_manager.hpp"

namespace glim {
class AsyncGlobalMapping;
class AsyncSubMapping;
} // namespace glim

namespace gtsam {
class NonlinearFactorGraph;
class Values;
} // namespace gtsam

namespace gtsam_points {
class ISAM2Ext;
} // namespace gtsam_points

namespace dima_lio_glim_backend {

struct BackendPipelineConfig {
  std::string glim_config_dir;
  int optimization_interval_sec = 1;
  int max_num_keyframes = 20;
  int max_num_voxels = 50000;
  int submap_target_num_points = 40000;
  double submap_voxel_resolution = 0.5;
  double odometry_rotation_sigma = 0.03;
  double odometry_translation_sigma = 0.15;
  bool enable_loop_closure = false;
  LoopClosureConfig loop_closure;
};

struct OptimizedSubmapSnapshot {
  struct TrajectoryPose {
    double stamp = 0.0;
    Eigen::Isometry3d original_world_pose = Eigen::Isometry3d::Identity();
    Eigen::Isometry3d optimized_map_pose = Eigen::Isometry3d::Identity();
  };

  int id = -1;
  Eigen::Isometry3d original_world_pose = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d optimized_map_pose = Eigen::Isometry3d::Identity();
  gtsam_points::PointCloud::ConstPtr cloud;
  std::vector<TrajectoryPose> trajectory;
};

class BackendPipeline {
public:
  explicit BackendPipeline(const BackendPipelineConfig &config);
  ~BackendPipeline();

  BackendPipeline(const BackendPipeline &) = delete;
  BackendPipeline &operator=(const BackendPipeline &) = delete;

  void insertFrame(const glim::EstimationFrame::ConstPtr &frame);
  std::size_t pump();
  void shutdown();

  std::vector<OptimizedSubmapSnapshot> optimizedSubmaps() const;
  std::size_t submapCount() const;
  int subMappingWorkload() const;
  int globalMappingWorkload() const;
  LoopClosureStats loopClosureStats() const;
  std::uint64_t injectedLoopCount() const;
  std::vector<VerifiedLoop> injectedLoops() const;

  std::vector<Eigen::Vector4d> exportPoints();
  void save(const std::string &path);

private:
  void recordOptimizedSubmaps(const std::vector<glim::SubMap::Ptr> &submaps);
  std::size_t forwardCompletedSubmaps();
  void injectVerifiedLoops(gtsam_points::ISAM2Ext &isam2,
                           gtsam::NonlinearFactorGraph &new_factors,
                           gtsam::Values &new_values);
  void replaceOdometryFactors(gtsam::NonlinearFactorGraph &new_factors);

  mutable std::mutex snapshots_mutex_;
  std::unordered_map<int, Eigen::Isometry3d> original_poses_;
  std::vector<OptimizedSubmapSnapshot> snapshots_;
  std::vector<VerifiedLoop> injected_loops_;
  std::unique_ptr<glim::AsyncSubMapping> sub_mapping_;
  std::unique_ptr<glim::AsyncGlobalMapping> global_mapping_;
  std::unique_ptr<LoopClosureManager> loop_closure_;
  int update_callback_id_ = -1;
  int smoother_callback_id_ = -1;
  std::atomic<std::uint64_t> injected_loop_count_{0};
  double odometry_rotation_sigma_ = 0.03;
  double odometry_translation_sigma_ = 0.15;
  bool shutdown_ = false;
};

} // namespace dima_lio_glim_backend
