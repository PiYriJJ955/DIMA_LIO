#include "dima_lio_glim_backend/loop_closure_manager.hpp"

#include <condition_variable>
#include <cmath>
#include <deque>
#include <mutex>
#include <set>
#include <stdexcept>
#include <thread>
#include <utility>

#include <gtsam_points/types/point_cloud_cpu.hpp>

namespace dima_lio_glim_backend {
namespace {

Eigen::Vector3d CloudCentroid(const gtsam_points::PointCloud &cloud) {
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  std::size_t count = 0;
  if (cloud.has_points()) {
    for (std::size_t i = 0; i < cloud.size(); ++i) {
      if (!cloud.points[i].head<3>().allFinite()) {
        continue;
      }
      sum += cloud.points[i].head<3>();
      ++count;
    }
  }
  if (count == 0) {
    return Eigen::Vector3d::Zero();
  }
  return sum / static_cast<double>(count);
}

Eigen::Isometry3d
ScanContextInitialGuess(const gtsam_points::PointCloud &query,
                        const gtsam_points::PointCloud &candidate,
                        double scan_context_yaw) {
  Eigen::Isometry3d candidate_T_query = Eigen::Isometry3d::Identity();
  candidate_T_query.linear() =
      Eigen::AngleAxisd(-scan_context_yaw, Eigen::Vector3d::UnitZ())
          .toRotationMatrix();
  candidate_T_query.translation() =
      CloudCentroid(candidate) -
      candidate_T_query.linear() * CloudCentroid(query);
  return candidate_T_query;
}

} // namespace

struct LoopClosureManager::Impl {
  struct Record {
    int id = -1;
    Eigen::Isometry3d world_pose = Eigen::Isometry3d::Identity();
    gtsam_points::PointCloud::ConstPtr cloud;
    Eigen::Isometry3d leveled_from_original = Eigen::Isometry3d::Identity();
  };

  Impl(const LoopClosureConfig &config_in,
       std::function<void()> on_loop_ready_in)
      : config(config_in), scan_context(config.scan_context),
        verifier(config.verification),
        on_loop_ready(std::move(on_loop_ready_in)), worker([this] { run(); }) {}

  // 后台线程等待子图队列。条件变量在等待时释放锁，醒来后重新检查任务和停止标志。
  void run() {
    while (true) {
      glim::SubMap::ConstPtr submap;
      {
        std::unique_lock<std::mutex> lock(mutex);
        condition.wait(lock, [this] { return stopping || !queue.empty(); });
        if (queue.empty() && stopping) {
          return;
        }
        submap = queue.front();
        queue.pop_front();
        processing = true;
      }

      process(submap);

      {
        std::lock_guard<std::mutex> lock(mutex);
        processing = false;
      }
      condition.notify_all();
    }
  }

  // 对一张完成的子图做检索和配准，通过后生成候选子图到查询子图的图约束。
  void process(const glim::SubMap::ConstPtr &submap) {
    // Scan Context assumes an upright cloud. Our MID360 IMU is mounted at
    // 23.5 degrees; remove roll/pitch for place recognition and verification,
    // then convert the verified transform back to the actual submap frames.
    // 先按子图位姿去除横滚、俯仰对描述和配准的影响，保持用于检索的水平参考。
    const auto &rotation = submap->T_world_origin.linear();
    const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
    Eigen::Isometry3d level = Eigen::Isometry3d::Identity();
    level.linear() = Eigen::AngleAxisd(-yaw, Eigen::Vector3d::UnitZ()) * rotation;
    auto upright = gtsam_points::transform(submap->frame, level);
    const int descriptor_index = scan_context.add(*upright);
    records.push_back({submap->id, submap->T_world_origin * level.inverse(),
                       upright, level});

    {
      std::lock_guard<std::mutex> lock(mutex);
      ++stats.descriptors;
    }

    // 描述距离只负责提出可能的历史位置，具体几何关系由下面的点云配准确认。
    const auto match = scan_context.detectLatest();
    if (!match) {
      return;
    }
    if (match->query_index != descriptor_index || match->candidate_index < 0 ||
        match->candidate_index >= static_cast<int>(records.size())) {
      return;
    }

    const Record &query = records[match->query_index];
    const Record &candidate = records[match->candidate_index];
    {
      std::lock_guard<std::mutex> lock(mutex);
      ++stats.candidates;
      stats.last_scan_context_distance = match->distance;
    }

    // 优先以两张水平子图在前端 world 中的相对位姿作为初猜。
    const Eigen::Isometry3d odometry_guess =
        candidate.world_pose.inverse() * query.world_pose;
    auto result =
        verifier.verify(*query.cloud, *candidate.cloud, odometry_guess);
    // 里程计初猜未通过验证时，用描述子提供的航向差和点云质心重新构造初猜。
    if (!result.accepted) {
      const Eigen::Isometry3d descriptor_guess = ScanContextInitialGuess(
          *query.cloud, *candidate.cloud, match->yaw_rad);
      result =
          verifier.verify(*query.cloud, *candidate.cloud, descriptor_guess);
    }

    bool notify = false;
    {
      std::lock_guard<std::mutex> lock(mutex);
      stats.last_fitness = result.fitness;
      stats.last_inlier_ratio = result.inlier_ratio;
      if (!result.accepted) {
        ++stats.rejected;
        return;
      }

      const auto pair = std::make_pair(candidate.id, query.id);
      if (!accepted_pairs.insert(pair).second) {
        return;
      }

      VerifiedLoop loop;
      loop.candidate_id = candidate.id;
      loop.query_id = query.id;
      // 配准得到的是水平坐标系下的变换，左右乘相应旋转后恢复两个原始子图的坐标表达。
      loop.candidate_T_query = candidate.leveled_from_original.inverse() *
                               result.candidate_T_query *
                               query.leveled_from_original;
      loop.scan_context_distance = match->distance;
      loop.fitness = result.fitness;
      loop.inlier_ratio = result.inlier_ratio;
      verified_loops.push_back(std::move(loop));
      ++stats.accepted;
      notify = true;
    }

    // 在互斥锁作用域外通知全局线程尝试优化，使回环更快进入位姿图。
    if (notify && on_loop_ready) {
      on_loop_ready();
    }
  }

  const LoopClosureConfig config;
  ScanContextDatabase scan_context;
  LoopClosureVerifier verifier;
  std::function<void()> on_loop_ready;

  mutable std::mutex mutex;
  std::condition_variable condition;
  std::deque<glim::SubMap::ConstPtr> queue;
  std::vector<VerifiedLoop> verified_loops;
  LoopClosureStats stats;
  bool stopping = false;
  bool processing = false;
  std::thread worker;

  std::vector<Record> records;
  std::set<std::pair<int, int>> accepted_pairs;
};

LoopClosureManager::LoopClosureManager(const LoopClosureConfig &config,
                                       std::function<void()> on_loop_ready) {
  if (config.rotation_sigma <= 0.0 || config.translation_sigma <= 0.0 ||
      config.robust_kernel_scale <= 0.0) {
    throw std::invalid_argument("Invalid loop factor noise configuration");
  }
  impl_ = std::make_unique<Impl>(config, std::move(on_loop_ready));
}

LoopClosureManager::~LoopClosureManager() { shutdown(); }

void LoopClosureManager::enqueue(const glim::SubMap::ConstPtr &submap) {
  if (!submap || !submap->frame || !submap->frame->has_points()) {
    throw std::invalid_argument("Cannot enqueue an empty submap");
  }

  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->stopping) {
      throw std::logic_error("Cannot enqueue after loop manager shutdown");
    }
    impl_->queue.push_back(submap);
  }
  impl_->condition.notify_one();
}

// 通知后台线程完成尚未处理的子图，并等待其退出释放资源。
void LoopClosureManager::shutdown() {
  if (!impl_) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->stopping = true;
  }
  impl_->condition.notify_all();
  if (impl_->worker.joinable()) {
    impl_->worker.join();
  }
}

// 取走当前已验证的约束，交给下一次 iSAM2 更新。
std::vector<VerifiedLoop> LoopClosureManager::takeVerifiedLoops() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  std::vector<VerifiedLoop> loops;
  loops.swap(impl_->verified_loops);
  return loops;
}

// 将节点尚未进图的回环放回队列，留待后续优化轮次处理。
void LoopClosureManager::returnVerifiedLoops(std::vector<VerifiedLoop> loops) {
  if (loops.empty()) {
    return;
  }
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->verified_loops.insert(impl_->verified_loops.begin(),
                               std::make_move_iterator(loops.begin()),
                               std::make_move_iterator(loops.end()));
}

std::size_t LoopClosureManager::workload() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->queue.size() + (impl_->processing ? 1U : 0U);
}

std::size_t LoopClosureManager::pendingLoopCount() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->verified_loops.size();
}

LoopClosureStats LoopClosureManager::stats() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->stats;
}

const LoopClosureConfig &LoopClosureManager::config() const {
  return impl_->config;
}

} // namespace dima_lio_glim_backend
