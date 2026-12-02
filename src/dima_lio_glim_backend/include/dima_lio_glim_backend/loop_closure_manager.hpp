#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

#include <Eigen/Geometry>
#include <glim/mapping/sub_map.hpp>

#include "dima_lio_glim_backend/loop_closure_verifier.hpp"
#include "dima_lio_glim_backend/scan_context.hpp"

namespace dima_lio_glim_backend {

struct LoopClosureConfig {
  ScanContextConfig scan_context;
  LoopVerificationConfig verification;
  double rotation_sigma = 0.08;
  double translation_sigma = 0.25;
  double robust_kernel_scale = 1.0;
};

struct VerifiedLoop {
  int candidate_id = -1;
  int query_id = -1;
  Eigen::Isometry3d candidate_T_query = Eigen::Isometry3d::Identity();
  double scan_context_distance = 0.0;
  double fitness = 0.0;
  double inlier_ratio = 0.0;
};

struct LoopClosureStats {
  std::uint64_t descriptors = 0;
  std::uint64_t candidates = 0;
  std::uint64_t accepted = 0;
  std::uint64_t rejected = 0;
  double last_scan_context_distance = 0.0;
  double last_fitness = 0.0;
  double last_inlier_ratio = 0.0;
};

class LoopClosureManager {
public:
  explicit LoopClosureManager(const LoopClosureConfig &config,
                              std::function<void()> on_loop_ready = {});
  ~LoopClosureManager();

  LoopClosureManager(const LoopClosureManager &) = delete;
  LoopClosureManager &operator=(const LoopClosureManager &) = delete;

  void enqueue(const glim::SubMap::ConstPtr &submap);
  void shutdown();

  std::vector<VerifiedLoop> takeVerifiedLoops();
  void returnVerifiedLoops(std::vector<VerifiedLoop> loops);
  std::size_t workload() const;
  std::size_t pendingLoopCount() const;
  LoopClosureStats stats() const;

  const LoopClosureConfig &config() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace dima_lio_glim_backend
