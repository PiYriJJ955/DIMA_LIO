

#ifndef DIMA_LIO_H_
#define DIMA_LIO_H_

#include <queue>
#include <vector>
#include <iostream>
#include <cassert>
#include <filesystem>

#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>

#include "basic/alias.h"
#include "common/ds.h"
#include "common/timer.h"
#include "params.h"
#include "ESKF.h"
#include "match_diagnostics.h"
#include "OctVoxMap/OctVoxMap.hpp"
#include "OctVoxMap/VoxelGridFilter.h"
#include "ros/ROSWrapper.h"

namespace LI2Sup{

class DimaLIO{
public:
  DimaLIO(){};
  ~DimaLIO(){};

  void setROSWrapper(const ROSWrapper::Ptr& wrapper){
    data_wrapper_ = wrapper;
  }
  virtual void init();
  void process();
  void saveMap();
  void printTimeRecord();

protected:
  void stateWaitKFInit();
  void stateWaitMapInit();
  void stateProcess();
  /// Re-enter the KF init state from a subclass (relocation self-recovery).
  void RestartKFInit() {
    state_fn_ = &DimaLIO::stateWaitKFInit;
  }
  virtual bool kf_init();
  virtual bool map_init();
  void Propagation_Undistort();
  void DownSample();
  void Observe();
  virtual void UpdateMap();
  virtual void Output();
  /// Called once per tracking frame with the published match metrics.
  /// Subclasses (relocation) use it to detect divergence and self-recover.
  virtual void OnTrackingDiagnostics(const MatchDiagnostics& metrics) {}
  void PublishMatchDiagnostics(MatchDiagnostics metrics, const BASIC::SE3& pose);
  MatchDiagnostics PublishTrackingDiagnostics(double processing_time_ms);
  void caceData();
  void ProcessCaceMap();

  using StateFn = void (DimaLIO::*)();
  using OctVoxMapType = OctVoxMap<BASIC::V3, BASIC::scalar>;
  using KNNHeapType = KNNHeap<5, BASIC::V3>;
  StateFn state_fn_;
  ESKF::Ptr kf_;
  OctVoxMapType::Ptr ivox_;
  VoxelGridClosest<BASIC::PointType> voxel_grid_fliter_;
  ROSWrapper::Ptr data_wrapper_;
  MeasureGroup measures_;
  
  bool flg_init_ = false;
  bool flg_first_scan_ = true;
  std::vector<DynamicState> propagate_states_;
  BASIC::CloudPtr scan_undistort_full_;
  BASIC::CloudPtr ds_undistort_;
  BASIC::CloudPtr point_map_, world_pc_, ds_world_;
  int frame_num_ = 0;
  BASIC::SE3 sys_init_pose_;
  BASIC::SE3 last_pose_;

  std::size_t effect_knn_num_ = 0;
  std::size_t match_candidate_points_ = 0;
  std::size_t match_inlier_points_ = 0;
  double match_absolute_residual_sum_ = 0.0;
  double match_squared_residual_sum_ = 0.0;
  std::uint32_t match_observation_iterations_ = 0;
  std::uint64_t match_diagnostics_frame_index_ = 0;
  std::uint64_t backend_frame_index_ = 0;
  int backend_publish_counter_ = 0;
  BASIC::VV3 points_world_v3_, points_body_v3_;
  alignas(64) bool effect_mask_[20000] = {false};
  alignas(64) bool effect_knn_mask_[20000] = {false};
  std::vector<int> effect_knn_idxs_;
  std::vector<std::pair<BASIC::M6, BASIC::V6>> H_R_;
  std::vector<std::array<double, 4>> abcd_vec_;
  int pcd_index_ = -1;

  Timer time_record_;
};

} // namespace END.

#endif
