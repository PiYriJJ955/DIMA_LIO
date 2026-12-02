
#include "lio/dima_lio_reloc.h"
#include "lio/relocation_submap.h"
#include "lio/extrinsic_conventions.h"

#include <chrono>
#include <limits>
#include <sys/resource.h>
#include <tbb/parallel_for.h>
#include <tbb/blocked_range.h>
#include <tbb/concurrent_vector.h>
#include <tbb/enumerable_thread_specific.h>

#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/filters/voxel_grid.h>


using namespace BASIC;

namespace LI2Sup{

inline bool calc_plane_coeff(const int N, const std::array<V3, 5>& points, std::array<double, 4>& abcd)
{
  Eigen::Vector3d normvec;
  if (N == 5) {
    Eigen::Matrix<double, 5, 3> A;
    Eigen::Matrix<double, 5, 1> b;
    for (int j = 0; j < 5; j++) {
      A.row(j) = points[j].cast<double>();
      b(j) = -1.0;
    }
    normvec = A.colPivHouseholderQr().solve(b);
  }
  else {
    Eigen::Matrix<double, 4, 3> A;
    Eigen::Matrix<double, 4, 1> b;

    for (int j = 0; j < N; j++) {
      A.row(j) = points[j].cast<double>();
      b(j) = -1.0;
    }
    normvec = A.colPivHouseholderQr().solve(b);
  }

  double n = normvec.norm();
  if (n < 1e-6f) return false;

  abcd[3] = 1.0 / n;
  normvec *= abcd[3];
  abcd[0] = normvec[0];
  abcd[1] = normvec[1];
  abcd[2] = normvec[2];
  
  for (int i = 0; i < N; ++i) {
    const V3& p = points[i];
    auto dist = abcd[0] * p(0) + abcd[1] * p(1) + abcd[2] * p(2) + abcd[3];
    if (std::abs(dist) > 0.1) return false;
  }
  return true;
}


inline bool compute_error(
  const std::array<double, 4>& abcd, const V3& point, 
  const float length, scalar& error)
{
  error = abcd[0] * point[0] + abcd[1] * point[1] + abcd[2] * point[2] + abcd[3];
  return length > 81 * error * error;
}


void DimaLIOReLoc::init(){
  if(g_save_map){
    LOG(WARNING) << YELLOW
                 << " ---> [DimaLIO]: Map saving is disabled in relocation mode."
                 << RESET;
    g_save_map = false;
  }

  ivox_.reset(new OctVoxMapType(OctVoxMapType::Options{g_ivox_resolution, g_ivox_capacity}));
  kf_.reset(new ESKF());
  data_wrapper_->setESKF(kf_);
  
  scan_undistort_full_.reset(new PointCloudType());
  ds_undistort_.reset(new PointCloudType());
  world_pc_.reset(new PointCloudType());
  ds_world_.reset(new PointCloudType());
  point_map_.reset(new PointCloudType());
  init_obs_data_.reset(new PointCloudType());
  
  points_world_v3_.reserve(21000);
  abcd_vec_.resize(20000);
  effect_knn_idxs_.resize(20000);
  voxel_grid_fliter_.setLeafSize(g_voxel_fliter_size);

  LOG(INFO) << GREEN << " ---> [DimaLIO]: initialized." << RESET;

  auto start_time = std::chrono::high_resolution_clock::now();
  DimaLIOReLoc::map_init();
  auto end_time = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
  LOG(INFO) << GREEN << " ---> [DimaLIO]: Map init success. Time: " << duration.count() << " ms." << RESET;

  state_fn_ = &DimaLIOReLoc::stateWaitKFInit;
}


bool DimaLIOReLoc::map_init(){
  static bool pcd_loaded = false;
  if(pcd_loaded) return true;

  std::string map_name = g_save_map_dir + "/" + g_map_name;
  if(pcl::io::loadPCDFile<PointType>(map_name, *point_map_) == -1){
    LOG(ERROR) << RED << " ---> Load map failed. File: " << map_name << RESET;
    return false;
  }

  std::vector<int> useless_indices;
  pcl::removeNaNFromPointCloud(*point_map_, *point_map_, useless_indices);

  VV3 point_map_v3;
  point_map_v3.reserve(point_map_->size());
  for(const auto& point: *point_map_){
    V3 pt(point.x, point.y, point.z);
    point_map_v3.push_back(pt);
  }

  ivox_->insert(point_map_v3);

  LOG(INFO) << GREEN << " ---> Load map success. File: " << map_name << RESET;
  LOG(INFO) << GREEN << " ---> Map size: " << point_map_->size() << RESET;
  ivox_->printInfo();

  pcd_loaded = true;

  data_wrapper_->set_global_map(point_map_);
  data_wrapper_->set_initial_data(re_init_pose_, flg_get_init_guess_);
  return true;
}


bool DimaLIOReLoc::kf_init(){
  const int need_init_frames = 10;
  static int imu_cout = 0;
  static int init_frame_count = 0;
  static V3 mean_gyro = V3::Zero();
  static V3 mean_acce = V3::Zero();

  auto publish_initialization =
      [this](MatchDiagnostics metrics, const SE3& pose) {
        if (!g_match_diagnostics_enable) {
          return;
        }
        metrics.source_time = measures_.lidar.start_time;
        metrics.raw_points = static_cast<std::uint32_t>(
            measures_.lidar.pc ? measures_.lidar.pc->size() : 0);
        PublishMatchDiagnostics(metrics, pose);
      };

  /// get init guess from ROS topic.
  if(flg_get_init_guess_){
    imu_cout = 0;
    init_frame_count = 0;
    init_obs_data_->clear();
    mean_gyro = V3::Zero();
    mean_acce = V3::Zero();
    flg_get_init_guess_ = false;
    MatchDiagnostics metrics;
    metrics.phase = MatchPhase::INITIALIZING;
    publish_initialization(metrics, re_init_pose_);
    return false;
  }

  CloudPtr point_cloud_pcl = CloudPtr(new PointCloudType());
  for(std::size_t i = 0; i < measures_.lidar.pc->size(); i++){
    auto p = measures_.lidar.pc->points[i];
    PointType point;
    point.x = p.x;
    point.y = p.y;
    point.z = p.z;
    point.intensity = p.intensity;
    point_cloud_pcl->points.push_back(point);
  }

  if(init_frame_count < need_init_frames){
    *init_obs_data_ += *point_cloud_pcl;
  }
  init_frame_count++;

  for(auto& imu: measures_.imu){
    imu_cout ++;
    mean_gyro += (imu.gyr - mean_gyro) / imu_cout;
    mean_acce += (imu.acc - mean_acce) / imu_cout;
  }

  if(imu_cout < 20){
    MatchDiagnostics metrics;
    metrics.phase = MatchPhase::INITIALIZING;
    publish_initialization(metrics, re_init_pose_);
    return false;
  }

  if(init_frame_count < need_init_frames){
    MatchDiagnostics metrics;
    metrics.phase = MatchPhase::INITIALIZING;
    publish_initialization(metrics, re_init_pose_);
    return false;
  }

  LOG(INFO) << YELLOW << " ---> INIT start... obs_data size: " << init_obs_data_->size() << " target size: " << point_map_->size() << RESET;

  V3 gravity = - mean_acce * g_gravity_norm / mean_acce.norm();
  V3 ref_gravity(0, 0, - g_gravity_norm);
  M3 init_guess_R_ = GravityAlignedSeedRotation<scalar>(
      re_init_pose_.R_, gravity, ref_gravity);
  V3 init_guess_t_ = re_init_pose_.t_;
  M4 init_guess_T = M4::Identity();
  init_guess_T.block<3, 3>(0, 0) = init_guess_R_;
  init_guess_T.block<3, 1>(0, 3) = init_guess_t_;


  pcl::PointCloud<pcl::PointXYZI>::Ptr tmp_src(new pcl::PointCloud<pcl::PointXYZI>());
  pcl::transformPointCloud(*init_obs_data_, *tmp_src, g_lidar_imu.matrix().cast<float>());
  // Keep the full fixed map in ivox_ for tracking, but do initialization
  // against a local crop. SC/submap verification supplies the initial pose.
  pcl::PointCloud<pcl::PointXYZI>::Ptr registration_target(new pcl::PointCloud<pcl::PointXYZI>());
  for (const auto & point : *point_map_) {
    if (InRelocationSubmap(point.x, point.y, init_guess_t_.x(), init_guess_t_.y(),
                          g_reloc_submap_radius)) {
      registration_target->push_back(point);
    }
  }
  pcl::PointCloud<pcl::PointXYZI>::Ptr registration_source(new pcl::PointCloud<pcl::PointXYZI>());
  pcl::PointCloud<pcl::PointXYZI>::Ptr local_source(new pcl::PointCloud<pcl::PointXYZI>());
  // The 30m target covers the 25m scan plus parking error and the mount
  // offset. Distant scan returns have no counterpart in this target and
  // would inflate PCL's final fitness even at the correct pose.
  for (const auto & point : *tmp_src) {
    if (std::isfinite(point.z) && InRelocationSubmap(point.x, point.y, 0.0, 0.0, 25.0)) {
      local_source->push_back(point);
    }
  }
  pcl::VoxelGrid<pcl::PointXYZI> voxel;
  voxel.setLeafSize(0.25f, 0.25f, 0.25f);
  voxel.setInputCloud(local_source);
  voxel.filter(*registration_source);
  LOG(INFO) << " ---> Local relocation target=" << registration_target->size()
            << "/" << point_map_->size() << " source=" << registration_source->size()
            << " radius=" << g_reloc_submap_radius << " m";
  if (registration_target->size() < 500 || registration_source->size() < 500) {
    imu_cout = 0;
    init_frame_count = 0;
    init_obs_data_->clear();
    mean_gyro = V3::Zero();
    mean_acce = V3::Zero();
    MatchDiagnostics metrics;
    metrics.phase = MatchPhase::INIT_FAILED;
    metrics.icp_fitness = std::numeric_limits<double>::infinity();
    publish_initialization(metrics, re_init_pose_);
    LOG(WARNING) << " ---> Local relocation rejected: insufficient target/source points";
    return false;
  }

  pcl::NormalDistributionsTransform<pcl::PointXYZI, pcl::PointXYZI> ndt;
  ndt.setTransformationEpsilon(1e-4);
  ndt.setEuclideanFitnessEpsilon(1e-4);
  ndt.setMaximumIterations(25);
  ndt.setResolution(1.0);
  ndt.setInputTarget(registration_target);

  pcl::IterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI> icp;
  icp.setMaxCorrespondenceDistance(4.0);
  icp.setMaximumIterations(40);
  icp.setTransformationEpsilon(1e-4);
  icp.setEuclideanFitnessEpsilon(1e-4);
  icp.setRANSACIterations(0);
  icp.setInputTarget(registration_target);

  ndt.setInputSource(registration_source);
  icp.setInputSource(registration_source);

  pcl::PointCloud<pcl::PointXYZI>::Ptr unused_result(new pcl::PointCloud<pcl::PointXYZI>());
  const auto alignment_start = std::chrono::steady_clock::now();
  ndt.align(*unused_result, init_guess_T.matrix().cast<float>());
  icp.align(*unused_result, ndt.getFinalTransformation());

  const bool ndt_converged = ndt.hasConverged();
  const double ndt_fitness = ndt.getFitnessScore();
  const bool icp_converged = icp.hasConverged();
  const double icp_fitness = icp.getFitnessScore();
  const double alignment_time_ms =
      std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - alignment_start).count();

  if (icp_converged == false || icp_fitness > 1.5)
  // if (icp.hasConverged() == false)
  {
    /// reset init state.
    imu_cout = 0;
    init_frame_count = 0;
    init_obs_data_->clear();
    mean_gyro = V3::Zero();
    mean_acce = V3::Zero();
    MatchDiagnostics metrics;
    metrics.phase = MatchPhase::INIT_FAILED;
    metrics.processing_time_ms = alignment_time_ms;
    metrics.ndt_converged = ndt_converged;
    metrics.ndt_fitness = ndt_fitness;
    metrics.icp_converged = icp_converged;
    metrics.icp_fitness = icp_fitness;
    publish_initialization(metrics, re_init_pose_);
    LOG(INFO) << RED << " ---> Global ICP Converged Fail! FitnessScore: " << icp_fitness << RESET;
    return false;
  } else{
    init_guess_T = icp.getFinalTransformation().cast<scalar>();
    LOG(INFO) << GREEN << " ---> Global ICP Converged Succeed! FitnessScore: " << icp_fitness << RESET;
  }

  LOG(INFO) << GREEN << "\n" << init_guess_T << RESET;

  ESKF::Options options;
  options.gyro_var_ = g_imu_ng;
  options.acce_var_ = g_imu_na;
  options.bias_gyro_var_ = g_imu_nbg;
  options.bias_acce_var_ = g_imu_nba;
  options.num_iterations_ = g_kf_max_iterations;
  options.quit_eps_ = g_kf_quit_eps;

  float imu_scale = g_gravity_norm / mean_acce.norm();
  kf_->SetInitialConditions(options, mean_gyro, V3::Zero(), imu_scale, ref_gravity);
  auto state = kf_->GetSysState();
  /// The horizontal initial state of the imu in the robot coordinate system.
  state.R = SO3(init_guess_T.block<3, 3>(0, 0));
  state.p = init_guess_T.block<3, 1>(0, 3);
  state.timestamp = -1.0;
  kf_->SetX(state);
  sys_init_pose_ = kf_->GetSE3();

  MatchDiagnostics metrics;
  metrics.phase = MatchPhase::INITIALIZING;
  metrics.processing_time_ms = alignment_time_ms;
  metrics.ndt_converged = ndt_converged;
  metrics.ndt_fitness = ndt_fitness;
  metrics.icp_converged = icp_converged;
  metrics.icp_fitness = icp_fitness;
  publish_initialization(metrics, sys_init_pose_);

  {
    point_map_->clear();
    point_map_.reset(new PointCloudType());
    init_obs_data_->clear();
    init_obs_data_ = nullptr;
    data_wrapper_->set_initial_data(re_init_pose_, flg_get_init_guess_, true);
    /// The seed that produced this init must not re-fire once tracking
    /// resumes; a fresh /initialpose sets the request flag again.
    data_wrapper_->consume_reinit_request();
  }

  return true;
}


void DimaLIOReLoc::UpdateMap() {
  if(!g_update_map) return;
  
  static int __update_delay = 100;
  if(__update_delay > 0){
    __update_delay--;
    std::cout << "Update map Delay: " << 100 - __update_delay << " %" << std::endl;
    return;
  }

  const size_t ptsize = ds_undistort_->size();
  if (ptsize == 0) return;
  
  last_pose_ = kf_->GetSE3();
  points_world_v3_.resize(ptsize);
  
  const auto R = last_pose_.R_;
  const auto t = last_pose_.t_;
  
  for (size_t i = 0; i < ptsize; ++i) {
    const auto& pt = points_body_v3_[i];
    points_world_v3_[i] = R * pt + t;
  }
  
  ivox_->insert(points_world_v3_);

}


void DimaLIOReLoc::Output() {
  auto state = kf_->GetNavState();
  data_wrapper_->pub_odom(state);  

  Eigen::Matrix4f transformation = Eigen::Matrix4f::Identity();
  transformation.block<3, 3>(0, 0) = state.R.R_.cast<float>();
  transformation.block<3, 1>(0, 3) = state.p.cast<float>();

  CloudPtr world_pc(new PointCloudType());
  
  if(g_visual_map){
    static int count = -1;
    count++;
    if(count % g_pub_step != 0){
      return;
    }
    count = 0;
    if(g_visual_dense){
      pcl::transformPointCloud(*scan_undistort_full_, *world_pc, transformation);
      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
    }else{
      pcl::transformPointCloud(*ds_undistort_, *world_pc, transformation);
      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
    }
  }

}

void DimaLIOReLoc::StartReinit(const std::string& reason) {
  /// kf_init() frees point_map_ (the global NDT/ICP target) after the first
  /// successful init to save memory; reload it from disk for the re-run.
  if (!point_map_ || point_map_->empty()) {
    const std::string map_name = g_save_map_dir + "/" + g_map_name;
    point_map_.reset(new PointCloudType());
    if (pcl::io::loadPCDFile<PointType>(map_name, *point_map_) == -1) {
      LOG(ERROR) << RED << " ---> [DimaLIO]: re-init failed to reload map: "
                 << map_name << RESET;
      point_map_.reset(new PointCloudType());
      return;
    }
    std::vector<int> useless_indices;
    pcl::removeNaNFromPointCloud(*point_map_, *point_map_, useless_indices);
    LOG(INFO) << GREEN << " ---> [DimaLIO]: re-init reloaded map. "
              << point_map_->size() << " points." << RESET;
  }

  /// Route back through kf_init(): the guess flag makes it clear its
  /// accumulators, and its success path re-creates the ESKF state from the
  /// converged global NDT+ICP transform.
  flg_get_init_guess_ = true;
  init_obs_data_.reset(new PointCloudType());
  RestartKFInit();

  LOG(WARNING) << YELLOW << " ---> [DimaLIO]: " << reason
               << "; re-running global localization from t = ("
               << re_init_pose_.t_.transpose().format(
                      Eigen::IOFormat(3, Eigen::DontAlignCols, ", ", ""))
               << ")." << RESET;
}


void DimaLIOReLoc::OnTrackingDiagnostics(const MatchDiagnostics& metrics) {
  /// A seed injected at any time re-localizes immediately: during init the
  /// guess flag does it, and here it also covers stable-but-poor tracking,
  /// which the DEGRADED-only auto-recovery below would never pick up.
  if (data_wrapper_->consume_reinit_request()) {
    degraded_frames_ = 0;
    StartReinit("re-localization seed received");
    return;
  }

  if (!g_reloc_auto_reinit) {
    return;
  }

  if (metrics.phase == MatchPhase::TRACKING) {
    degraded_frames_ = 0;
    /// Remember the last clearly-healthy pose as the recovery seed. The
    /// green threshold keeps a borderline wobble from poisoning the guess
    /// with a half-diverged pose.
    if (metrics.score >= g_match_green_score) {
      last_good_pose_ = kf_->GetSE3();
      has_good_pose_ = true;
    }
    return;
  }

  if (metrics.phase != MatchPhase::DEGRADED) {
    return;
  }

  if (degraded_frames_ == 0) {
    degraded_since_ = metrics.source_time;
  }
  ++degraded_frames_;
  const double degraded_s = metrics.source_time - degraded_since_;
  if (degraded_s < g_reloc_reinit_degraded_s) {
    return;
  }
  if (metrics.source_time - last_reinit_time_ < g_reloc_reinit_min_interval_s) {
    return;
  }

  last_reinit_time_ = metrics.source_time;
  degraded_frames_ = 0;

  /// Without a good pose yet (e.g. the first global converge was a false
  /// minimum) retry from the configured/seed pose instead.
  if (has_good_pose_) {
    re_init_pose_ = last_good_pose_;
  }

  std::ostringstream reason;
  reason << "tracking DEGRADED for " << std::fixed << std::setprecision(1)
         << degraded_s << " s (score " << std::fixed << std::setprecision(1)
         << metrics.score << ")";
  StartReinit(reason.str());
}


} // namespace END.
