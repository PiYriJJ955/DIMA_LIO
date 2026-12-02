#include "dima_lio_glim_backend/backend_pipeline.hpp"

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <thread>
#include <utility>

#include <glim/mapping/async_global_mapping.hpp>
#include <glim/mapping/async_sub_mapping.hpp>
#include <glim/mapping/callbacks.hpp>
#include <glim/mapping/global_mapping.hpp>
#include <glim/mapping/sub_mapping_passthrough.hpp>
#include <glim/util/config.hpp>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam_points/optimizers/isam2_ext.hpp>

namespace dima_lio_glim_backend {

// 把异步子图线程、异步全局优化线程和回环验证接到一起。
BackendPipeline::BackendPipeline(const BackendPipelineConfig &config) {
  if (config.odometry_rotation_sigma <= 0.0 ||
      config.odometry_translation_sigma <= 0.0) {
    throw std::invalid_argument("Odometry factor sigmas must be positive");
  }
  odometry_rotation_sigma_ = config.odometry_rotation_sigma;
  odometry_translation_sigma_ = config.odometry_translation_sigma;
  if (config.glim_config_dir.empty()) {
    throw std::invalid_argument("GLIM config directory must not be empty");
  }

  glim::GlobalConfig::instance(config.glim_config_dir, true);

  // 子图直接使用 DIMA-LIO 提供的里程计，将多帧点云累积在局部地图内。
  glim::SubMappingPassthroughParams submap_params;
  submap_params.max_num_keyframes = config.max_num_keyframes;
  submap_params.max_num_voxels = config.max_num_voxels;
  submap_params.submap_target_num_points = config.submap_target_num_points;
  submap_params.submap_voxel_resolution = config.submap_voxel_resolution;

  auto sub_mapping =
      std::make_shared<glim::SubMappingPassthrough>(submap_params);
  sub_mapping_ = std::make_unique<glim::AsyncSubMapping>(sub_mapping);

  update_callback_id_ = glim::GlobalMappingCallbacks::on_update_submaps.add(
      [this](const std::vector<glim::SubMap::Ptr> &submaps) {
        recordOptimizedSubmaps(submaps);
      });

  // 本配置关闭 GLIM 自带的 IMU 和配准因子路径，由 DIMA 相邻约束和验证后的回环连接子图。
  glim::GlobalMappingParams global_params;
  global_params.enable_gpu = false;
  global_params.enable_imu = false;
  global_params.enable_between_factors = false;
  global_params.between_registration_type = "NONE";
  global_params.registration_error_factor_type = "NONE";
  global_params.min_implicit_loop_overlap = 1.1;
  auto global_mapping = std::make_shared<glim::GlobalMapping>(global_params);
  global_mapping_ = std::make_unique<glim::AsyncGlobalMapping>(
      global_mapping, std::max(1, config.optimization_interval_sec));

  if (config.enable_loop_closure) {
    loop_closure_ =
        std::make_unique<LoopClosureManager>(config.loop_closure, [] {
          glim::GlobalMappingCallbacks::request_to_optimize();
        });
  }
  // 在 iSAM2 消化新因子前替换相邻里程计的噪声，再注入已验证回环。
  smoother_callback_id_ =
      glim::GlobalMappingCallbacks::on_smoother_update.add(
          [this](gtsam_points::ISAM2Ext &isam2,
                 gtsam::NonlinearFactorGraph &new_factors,
                 gtsam::Values &new_values) {
            replaceOdometryFactors(new_factors);
            injectVerifiedLoops(isam2, new_factors, new_values);
          });
}

BackendPipeline::~BackendPipeline() { shutdown(); }

// 将已选中的 GLIM 帧放入子图线程的输入队列。
void BackendPipeline::insertFrame(
    const glim::EstimationFrame::ConstPtr &frame) {
  if (!frame) {
    throw std::invalid_argument("Cannot insert a null GLIM frame");
  }
  if (shutdown_) {
    throw std::logic_error("Cannot insert a frame after backend shutdown");
  }
  sub_mapping_->insert_frame(frame);
}

std::size_t BackendPipeline::pump() {
  if (shutdown_) {
    return 0;
  }
  return forwardCompletedSubmaps();
}

// 先结束子图并转发尾段，再等待回环线程，最后收尾全局优化线程。
void BackendPipeline::shutdown() {
  if (shutdown_) {
    return;
  }

  sub_mapping_->join();
  forwardCompletedSubmaps();

  if (loop_closure_) {
    loop_closure_->shutdown();
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(5);
    // 在有限等待期内请优化线程消化验证完的回环。
    while (loop_closure_->pendingLoopCount() > 0 &&
           std::chrono::steady_clock::now() < deadline) {
      glim::GlobalMappingCallbacks::request_to_optimize();
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  }
  global_mapping_->join();

  if (smoother_callback_id_ >= 0) {
    glim::GlobalMappingCallbacks::on_smoother_update.remove(
        smoother_callback_id_);
    smoother_callback_id_ = -1;
  }

  if (update_callback_id_ >= 0) {
    glim::GlobalMappingCallbacks::on_update_submaps.remove(update_callback_id_);
    update_callback_id_ = -1;
  }
  shutdown_ = true;
}

std::vector<OptimizedSubmapSnapshot> BackendPipeline::optimizedSubmaps() const {
  std::lock_guard<std::mutex> lock(snapshots_mutex_);
  return snapshots_;
}

std::size_t BackendPipeline::submapCount() const {
  std::lock_guard<std::mutex> lock(snapshots_mutex_);
  return snapshots_.size();
}

int BackendPipeline::subMappingWorkload() const {
  return sub_mapping_ ? sub_mapping_->workload() : 0;
}

int BackendPipeline::globalMappingWorkload() const {
  return global_mapping_ ? global_mapping_->workload() : 0;
}

LoopClosureStats BackendPipeline::loopClosureStats() const {
  return loop_closure_ ? loop_closure_->stats() : LoopClosureStats{};
}

std::uint64_t BackendPipeline::injectedLoopCount() const {
  return injected_loop_count_.load();
}

std::vector<VerifiedLoop> BackendPipeline::injectedLoops() const {
  std::lock_guard<std::mutex> lock(snapshots_mutex_);
  return injected_loops_;
}

std::vector<Eigen::Vector4d> BackendPipeline::exportPoints() {
  if (!global_mapping_) {
    return {};
  }
  return global_mapping_->export_points();
}

void BackendPipeline::save(const std::string &path) {
  if (!global_mapping_) {
    throw std::logic_error("GLIM global mapping is not initialized");
  }
  global_mapping_->save(path);
}

// 优化回调保存快照：优化后原点位姿、原始原点位姿、局部点云、以及两套帧轨迹。
void BackendPipeline::recordOptimizedSubmaps(
    const std::vector<glim::SubMap::Ptr> &submaps) {
  std::lock_guard<std::mutex> lock(snapshots_mutex_);

  snapshots_.clear();
  snapshots_.reserve(submaps.size());
  for (const auto &submap : submaps) {
    if (!submap) {
      continue;
    }

    OptimizedSubmapSnapshot snapshot;
    snapshot.id = submap->id;
    snapshot.optimized_map_pose = submap->T_world_origin;
    snapshot.cloud = submap->frame;

    const auto original = original_poses_.find(submap->id);
    snapshot.original_world_pose = original == original_poses_.end()
                                       ? submap->T_world_origin
                                       : original->second;
    snapshot.trajectory.reserve(submap->odom_frames.size());
    for (const auto &frame : submap->odom_frames) {
      if (!frame) {
        continue;
      }
      OptimizedSubmapSnapshot::TrajectoryPose pose;
      pose.stamp = frame->stamp;
      pose.original_world_pose = frame->T_world_sensor();
      // 用子图整体修正乘原先的帧位姿，所以同子图内各帧的相对几何保持刚性。
      pose.optimized_map_pose = snapshot.optimized_map_pose *
                                snapshot.original_world_pose.inverse() *
                                pose.original_world_pose;
      snapshot.trajectory.push_back(std::move(pose));
    }
    snapshots_.push_back(std::move(snapshot));
  }

  std::sort(snapshots_.begin(), snapshots_.end(),
            [](const auto &lhs, const auto &rhs) { return lhs.id < rhs.id; });
}

// 一份子图同时送回环和全局图，并保存其未修正原点供结果换算。
std::size_t BackendPipeline::forwardCompletedSubmaps() {
  auto submaps = sub_mapping_->get_results();
  for (const auto &submap : submaps) {
    if (!submap) {
      continue;
    }
    {
      std::lock_guard<std::mutex> lock(snapshots_mutex_);
      original_poses_.try_emplace(submap->id, submap->T_world_origin);
    }
    if (loop_closure_) {
      loop_closure_->enqueue(submap);
    }
    global_mapping_->insert_submap(submap);
  }
  return submaps.size();
}

// 回环两端的节点必须已存在或同批加入，否则把此边交回等待。
void BackendPipeline::injectVerifiedLoops(
    gtsam_points::ISAM2Ext &isam2, gtsam::NonlinearFactorGraph &new_factors,
    gtsam::Values &new_values) {
  if (!loop_closure_) {
    return;
  }

  using gtsam::symbol_shorthand::X;
  auto loops = loop_closure_->takeVerifiedLoops();
  std::vector<VerifiedLoop> deferred;
  for (auto &loop : loops) {
    const gtsam::Key candidate_key = X(loop.candidate_id);
    const gtsam::Key query_key = X(loop.query_id);
    const bool candidate_ready =
        isam2.valueExists(candidate_key) || new_values.exists(candidate_key);
    const bool query_ready =
        isam2.valueExists(query_key) || new_values.exists(query_key);
    if (!candidate_ready || !query_ready) {
      deferred.push_back(std::move(loop));
      continue;
    }

    const auto &config = loop_closure_->config();
    gtsam::Vector6 sigmas;
    sigmas << config.rotation_sigma, config.rotation_sigma,
        config.rotation_sigma, config.translation_sigma,
        config.translation_sigma, config.translation_sigma;
    const auto gaussian = gtsam::noiseModel::Diagonal::Sigmas(sigmas);
    // Huber 核减小大残差对图优化的影响，旋转和平移各使用配置的标准差。
    const auto robust = gtsam::noiseModel::Robust::Create(
        gtsam::noiseModel::mEstimator::Huber::Create(
            config.robust_kernel_scale),
        gaussian);
    new_factors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        candidate_key, query_key, gtsam::Pose3(loop.candidate_T_query.matrix()),
        robust);
    {
      std::lock_guard<std::mutex> lock(snapshots_mutex_);
      injected_loops_.push_back(loop);
    }
    ++injected_loop_count_;
  }
  loop_closure_->returnVerifiedLoops(std::move(deferred));
}

// 保留相邻子图之间原来的相对测量值，用配置的噪声替换默认约束强度。
void BackendPipeline::replaceOdometryFactors(
    gtsam::NonlinearFactorGraph &new_factors) {
  // GLIM's isolation fallback uses precision 1e6 (sigma 1 mm). Replace
  // only those adjacent Pose3 factors, before adding verified loop factors,
  // so accumulated frontend drift can actually move during optimization.
  for (auto &factor : new_factors) {
    const auto between =
        boost::dynamic_pointer_cast<gtsam::BetweenFactor<gtsam::Pose3>>(factor);
    if (!between) {
      continue;
    }
    const gtsam::Symbol first(between->key1()), last(between->key2());
    if (first.chr() != 'x' || last.chr() != 'x' ||
        last.index() != first.index() + 1) {
      continue;
    }
    gtsam::Vector6 sigmas;
    sigmas << odometry_rotation_sigma_, odometry_rotation_sigma_,
        odometry_rotation_sigma_, odometry_translation_sigma_,
        odometry_translation_sigma_, odometry_translation_sigma_;
    factor = boost::make_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        between->key1(), between->key2(), between->measured(),
        gtsam::noiseModel::Diagonal::Sigmas(sigmas));
  }
}

} // namespace dima_lio_glim_backend
