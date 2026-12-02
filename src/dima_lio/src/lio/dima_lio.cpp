
// DIMA-LIO 建图前端。入口 process() 每次最多处理一组点云和 IMU 数据。
// 启动顺序：初始化滤波器 → 建立初始体素地图 → 按帧预测、匹配、入图和发布。
// 坐标约定：T_WI 将 IMU 坐标变换到世界坐标，g_lidar_imu 将输入点云坐标变换到 IMU 坐标。
// 双雷达同步包的输入点已经在 base_link 下，因此应按该配置理解 g_lidar_imu 的源坐标系。
#include "lio/dima_lio.h"

// chrono 提供单调时钟和时长类型。resource.h 提供进程 CPU 用时统计。
#include <chrono>
#include <sys/resource.h>
// TBB 将索引区间拆成子任务，并提供每线程独立的统计对象。
#include <tbb/parallel_for.h>
#include <tbb/blocked_range.h>
#include <tbb/concurrent_vector.h>
#include <tbb/enumerable_thread_specific.h>


// BASIC 声明向量、矩阵和位姿类型，例如 V3、M3、SO3 和 SE3。
using namespace BASIC;

namespace LI2Sup{

// 用 N 个邻点拟合平面 a*x+b*y+c*z+d=0，调用处保证 N 只能为 4 或 5。
// const 引用读取邻点时不复制数组。abcd 用可写引用传出平面参数。
inline bool calc_plane_coeff(const int N, const std::array<V3, 5>& points, std::array<double, 4>& abcd)
{
  // 先把常数项固定为 1，用最小二乘估计未归一化的法向量。
  Eigen::Vector3d normvec;
  if (N == 5) {
    // A 每行是一个邻点的 XYZ，b 每行是 -1，所以 A*n ≈ b。
    // Eigen::Matrix 的模板参数依次指定元素类型、行数和列数。
    Eigen::Matrix<double, 5, 3> A;
    Eigen::Matrix<double, 5, 1> b;
    for (int j = 0; j < 5; j++) {
      // row(j) 访问第 j 行。cast<double>() 将邻点坐标转换成双精度参与拟合。
      A.row(j) = points[j].cast<double>();
      b(j) = -1.0;
    }
    // 用带列主元的 QR 分解求超定系统的最小二乘解。
    normvec = A.colPivHouseholderQr().solve(b);
  }
  else {
    // 只有 4 个有效邻点时使用 4×3 系统，解法与 5 点分支一致。
    Eigen::Matrix<double, 4, 3> A;
    Eigen::Matrix<double, 4, 1> b;

    for (int j = 0; j < N; j++) {
      A.row(j) = points[j].cast<double>();
      b(j) = -1.0;
    }
    normvec = A.colPivHouseholderQr().solve(b);
  }

  // 法向量太小就拒绝结果，避免下面除以接近零的模长。
  double n = normvec.norm();
  if (n < 1e-6f) return false;

  // 法向量和常数项一起除以模长。此后代入点坐标得到的值是带符号距离，单位为米。
  abcd[3] = 1.0 / n;
  normvec *= abcd[3];
  abcd[0] = normvec[0];
  abcd[1] = normvec[1];
  abcd[2] = normvec[2];
  
  // 拟合完还要检查每个邻点。任何邻点距平面超过 0.1 米，就放弃这个平面。
  for (int i = 0; i < N; ++i) {
    const V3& p = points[i];
    auto dist = abcd[0] * p(0) + abcd[1] * p(1) + abcd[2] * p(2) + abcd[3];
    if (std::abs(dist) > 0.1) return false;
  }
  return true;
}


// 计算当前点到拟合平面的残差。返回值用于筛选，error 用引用传回残差。
inline bool compute_error(
  const std::array<double, 4>& abcd, const V3& point, 
  const float length, scalar& error)
{
  error = abcd[0] * point[0] + abcd[1] * point[1] + abcd[2] * point[2] + abcd[3];
  // length 是去畸变点在参考 IMU 坐标系中的模长。接受条件等价于
  // |error| < sqrt(length) / 9，较远的点允许更大的残差。
  return length > 81 * error * error;
}


void DimaLIO::init(){
  // 通过构造参数设置体素分辨率和容量。智能指针的 reset() 接管新建对象。
  ivox_.reset(new OctVoxMapType(OctVoxMapType::Options{g_ivox_resolution, g_ivox_capacity}));
  // 分配误差状态卡尔曼滤波器，并把滤波器句柄交给 ROS 数据封装层。
  kf_.reset(new ESKF());
  data_wrapper_->setESKF(kf_);
  
  // 准备整帧去畸变、降采样、世界系点云等中间缓存。
  scan_undistort_full_.reset(new PointCloudType());
  ds_undistort_.reset(new PointCloudType());
  // world_pc_ 给前端 PCD 缓存路径使用，ds_world_ 是另行分配的世界系缓冲。
  world_pc_.reset(new PointCloudType());
  ds_world_.reset(new PointCloudType());

  if(g_save_map){
    // 只有打开前端 PCD 保存时，才分配用于累积导出点云的缓存。
    point_map_.reset(new PointCloudType());
  }
  
  // reserve() 只预留容量，resize() 则实际创建可按下标访问的元素。
  points_world_v3_.reserve(21000);
  abcd_vec_.resize(20000);
  effect_knn_idxs_.resize(20000);
  // 设置每帧去畸变点云的降采样体素边长，单位为米。
  voxel_grid_fliter_.setLeafSize(g_voxel_fliter_size);

  // state_fn_ 是成员函数指针，第一阶段指向滤波器初始化状态。
  state_fn_ = &DimaLIO::stateWaitKFInit;

  // LOG(INFO) 使用流式运算符拼接日志，GREEN 和 RESET 控制颜色。
  LOG(INFO) << GREEN << " ---> [DimaLIO]: initialized." << RESET;
}


void DimaLIO::stateWaitKFInit()
{
  // 样本数不足时留在当前状态，等下一组同步数据继续累积。
  if (kf_init()) {
    state_fn_ = &DimaLIO::stateWaitMapInit;
    LOG(INFO) << GREEN << " ---> [DimaLIO]: KF init done" << RESET;
  }
}

void DimaLIO::stateWaitMapInit()
{
  // 初始地图建好后，把滤波器标记为已初始化，并切换至逐帧处理。
  if (map_init()) {
    kf_->init_ = true;
    state_fn_ = &DimaLIO::stateProcess;
    LOG(INFO) << GREEN << " ---> [DimaLIO]: Map init done" << RESET;
  }
}

void DimaLIO::process(){
  // sync_measure() 等最新 IMU 时间达到或超过扫描结束时间，再取出截至帧末的样本。
  // 这里用的是传感器采集时间。数据组未就绪时直接返回，等待下次调用。
  if(!data_wrapper_->sync_measure(measures_)){
    return;
  }
  // ->* 将成员函数指针绑定到当前对象，末尾的 () 调用该状态的处理函数。
  (this->*state_fn_)();
}


bool DimaLIO::kf_init(){
  // 假设初始化时设备静止。函数内的 static 变量只初始化一次，跨调用保留累计结果。
  // Zero() 构造零向量，三轴平均值从零开始累积。
  static int imu_cout = 0;
  static V3 mean_gyro = V3::Zero();
  static V3 mean_acce = V3::Zero();

  // 范围 for 逐个取出 IMU 样本。auto& 推导元素类型并按引用访问，避免复制。
  for(auto& imu: measures_.imu){
    imu_cout ++;
    // 在线均值公式：新均值 = 旧均值 + (新样本 - 旧均值) / 累计样本数。
    mean_gyro += (imu.gyr - mean_gyro) / imu_cout;
    mean_acce += (imu.acc - mean_acce) / imu_cout;
  }

  // 实际门槛是 50 个 IMU 样本。所需时间随采样频率和同步帧到达情况变化。
  if(imu_cout < 50){
    return false;
  }

  // 静止时加速度计测到的比力方向与重力相反。取反并统一模长后，
  // gravity 是 IMU 坐标系中的重力向量，ref_gravity 是世界系中沿 -Z 的目标重力。
  V3 gravity = - mean_acce * g_gravity_norm / mean_acce.norm();
  V3 ref_gravity(0, 0, - g_gravity_norm);
  // Eigen 先求把两个向量对齐的四元数，再转成 3×3 旋转矩阵。
  M3 init_rot = Quat::FromTwoVectors(gravity, ref_gravity).toRotationMatrix();
  // 第一列是 IMU 的 X 轴在对齐后坐标系里的方向。atan2(y,x) 求其水平投影的航向角。
  V3 n = init_rot.col(0);
  double yaw = atan2(n(1), n(0));

  // 重力只能确定横滚和俯仰。AngleAxis 表示绕世界 Z 轴旋转 -yaw，用于消去这部分航向。
  M3 R_yaw_inv = Eigen::AngleAxis<scalar>(-yaw, V3::UnitZ()).toRotationMatrix(); 

  // 矩阵从右向左作用，依次做重力对齐、消去初始航向、应用对应机器人朝向的标定旋转。
  M3 rot = g_lidar_robo_yaw * R_yaw_inv * init_rot;  

  // ESKF::Options 是滤波器类中的配置类型。前四项依次设置陀螺仪、加速度计及其零偏噪声。
  ESKF::Options options;
  options.gyro_var_ = g_imu_ng;
  options.acce_var_ = g_imu_na;
  options.bias_gyro_var_ = g_imu_nbg;
  options.bias_acce_var_ = g_imu_nba;
  // 设定每帧观测更新的迭代上限和提前结束的误差增量阈值。
  options.num_iterations_ = g_kf_max_iterations;
  options.quit_eps_ = g_kf_quit_eps;

  // 静止时平均角速度作为陀螺仪零偏初值。用重力模长与实测模长的比值校正加速度，
  // 同时把加速度计零偏初始化为零。
  float imu_scale = g_gravity_norm / mean_acce.norm();
  kf_->SetInitialConditions(options, mean_gyro, V3::Zero(), imu_scale, ref_gravity);
  // 取出状态副本，设置初始姿态、平移和时间后再写回滤波器。
  auto state = kf_->GetSysState();
  state.R = SO3(rot);
  state.p = g_odom_robo.t_;        // 以配置的机器人参考原点为基准设置初始平移。
  // back() 取本组最后一条 IMU 样本。达到样本门槛的这次调用已有可用样本。
  state.timestamp = measures_.imu.back().secs;
  kf_->SetX(state);
  // 保存初始位姿，后面的种子地图会用同一个位姿接收多帧点云。
  sys_init_pose_ = kf_->GetSE3();
  return true;
}


bool DimaLIO::map_init(){
  // 累计种子扫描帧。size_t 用于保存容器长度和点索引。
  frame_num_++;

  std::size_t ptsize = measures_.lidar.pc->size();
  points_world_v3_.resize(ptsize);

  // 输入点先经固定外参变到 IMU 系，再经初始位姿变到世界系。
  const SE3 transform = sys_init_pose_ * g_lidar_imu;

  // blocked_range 表示半开区间。TBB 将 [0, ptsize) 切成子区间，
  // [&] 让 Lambda 按引用访问外层变量。子任务只写各自的下标，无需共享写入锁。
  tbb::parallel_for(
    tbb::blocked_range<size_t>(0, ptsize),
    [&](const tbb::blocked_range<size_t>& r) {
      for (size_t idx = r.begin(); idx < r.end(); ++idx) {
        auto& point_pcl = measures_.lidar.pc->points[idx];
        // 从 PCL 点结构提取 XYZ 成为 Eigen 向量，再应用组合位姿。
        V3 point_body(point_pcl.x, point_pcl.y, point_pcl.z);
        points_world_v3_[idx] = transform * point_body;
      }
    }
  );

  // 并行变换结束后统一入图，并记录扫描结束时间作为后续 IMU 预测的观测时间基准。
  ivox_->insert(points_world_v3_);
  kf_->SetLastObsTime(measures_.lidar.end_time);

  // frame_num_ 从 0 开始数，完成 4 帧种子扫描后结束地图初始化。
  if(frame_num_ > 3){
    g_flg_map_init = false;
    return true;
  }
  return false;
}


void DimaLIO::stateProcess(){
  // 一帧先预测和去畸变，再降采样、匹配和修正，最后用修正位姿入图。
  // steady_clock 是单调时钟，适合量耗时，与录包的传感器时间独立。
  const auto diagnostics_start = std::chrono::steady_clock::now();
  frame_num_++;
  if(g_time_eva){
    // [this] 捕获当前对象指针。Evaluate() 执行 Lambda 并按名称记录该步骤用时。
    time_record_.Evaluate([this](){Propagation_Undistort();}, "[Undistort]");
    time_record_.Evaluate([this]() { DownSample(); }, "[DownSample]");
    time_record_.Evaluate([this]() { Observe(); }, "[Observe]");
    time_record_.Evaluate([this]() { UpdateMap(); }, "[UpdateMap]");
  }else{
    // 关闭分阶段计时时直接执行相同的四步，处理次序一致。
    Propagation_Undistort();
    DownSample();
    Observe();
    UpdateMap();
  }
  // 发布里程计和可选的可视化点云，再把已经耗费的处理时间换算成毫秒。
  Output();
  const double processing_time_ms =
      std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - diagnostics_start).count();
  const MatchDiagnostics metrics =
      PublishTrackingDiagnostics(processing_time_ms);
  // 虚函数把本帧匹配诊断交给派生类；基类默认实现为空。
  OnTrackingDiagnostics(metrics);
  // && 短路求值，只有启用后端才递增计数。达到配置的帧间隔后发布一帧。
  if (g_backend_frame_enable &&
      ++backend_publish_counter_ >= g_backend_frame_step) {
    backend_publish_counter_ = 0;
    // 后端收到降采样后的去畸变点云、修正后的位姿与速度、帧编号和匹配指标。
    data_wrapper_->pub_backend_frame(ds_undistort_, kf_->GetNavState(),
                                     ++backend_frame_index_, metrics);
  }
  // 根据前端保存配置缓存点云。闭环后端有自己的建图和保存流程。
  caceData();
}


void DimaLIO::caceData(){
  // 该函数负责可选的前端 PCD 导出。匹配用的体素地图由 UpdateMap() 更新。
  if(!g_save_map) return;
  // 用当前 IMU 位姿构造齐次矩阵，将点从去畸变参考坐标系变到世界系。
  // block<行数, 列数>(起始行, 起始列) 访问固定大小的子矩阵。
  auto state = kf_->GetNavState();
  Eigen::Matrix4f transformation = Eigen::Matrix4f::Identity();
  transformation.block<3, 3>(0, 0) = state.R.R_.cast<float>();
  transformation.block<3, 1>(0, 3) = state.p.cast<float>();

  // PCL 变换函数接收输入和输出对象的引用，* 解引用点云指针。
  // 过滤模式缓存降采样点，其余情况缓存完整去畸变点。
  if(g_if_filter){
    pcl::transformPointCloud(*ds_undistort_, *world_pc_, transformation);
  }else{
    pcl::transformPointCloud(*scan_undistort_full_, *world_pc_, transformation);
  }

  // 统计当前分片中的非空扫描帧。static 让计数跨帧保留。
  static int scan_wait_num = 0;
  if(!world_pc_->empty()){
    // PCL 点云的 += 将右侧点云追加到左侧点云。
    *point_map_ += *world_pc_;
    scan_wait_num++;
  }

  // 负间隔只在内存中累积。此处清的是分片计数，点云缓存继续保留。
  if(g_pcd_save_interval < 0) {
    scan_wait_num = 0;
    return;
  }

  // 首次进入分片路径时删除并重建 PCD 子目录，避免合并以前运行的分片。
  static bool rm_PCD_dir = false;
  if(!rm_PCD_dir){
    rm_PCD_dir = true;
    std::string cmd = "rm -rf " + g_save_map_dir + "/PCD";
    // system() 通过 shell 执行字符串。c_str() 提供 C 字符串，返回值这里未检查。
    // [[maybe_unused]] 允许编译器不报告未使用结果的警告。
    [[maybe_unused]] int res;
    res = system(cmd.c_str());
    cmd = "mkdir -p " + g_save_map_dir + "/PCD";
    res = system(cmd.c_str());
  }

  // 缓存非空且达到间隔时写一个编号分片，随后清空缓存与帧计数。
  if (point_map_->size() > 0 && scan_wait_num >= g_pcd_save_interval) {
    pcd_index_++;
    // to_string() 把数值编号转成文件名中的文本。
    std::string map_name(std::string(g_save_map_dir + "/PCD/scans_") + std::to_string(pcd_index_) +
                               std::string(".pcd"));
    LOG(INFO) << GREEN << " ---> current scan saved to /PCD/scans_" << pcd_index_ << "  size:  " << point_map_->size() << RESET;
    pcl::io::savePCDFileBinary(map_name, *point_map_);
    point_map_->clear();
    scan_wait_num = 0;
  }
}


void DimaLIO::ProcessCaceMap(){
  // 命名空间别名 fs 缩短 C++17 文件系统 API 的写法。
  namespace fs = std::filesystem;

  // 输入是分片目录，输出是保存目录与配置地图名组成的路径。
  std::string pcd_folder = g_save_map_dir + "/PCD";
  std::string output_map_name = g_save_map_dir + "/" + g_map_name;

  LOG(INFO) << YELLOW << " ---> Merging PCD fragments in: " << pcd_folder << RESET;

  // 合并点云持有成功读入的所有分片点。
  PointCloudType::Ptr merged_map(new PointCloudType());

  int count = 0;
  // 目录迭代器逐项访问目录。const auto& 读取条目而不复制。
  for (const auto& entry : fs::directory_iterator(pcd_folder)) {
    // 同时检查扩展名和文件名。find() 返回 npos 表示未找到子串。
    if (entry.path().extension() == ".pcd" &&
      entry.path().filename().string().find("scans_") != std::string::npos) {
      PointCloudType::Ptr tmp_cloud(new PointCloudType());
      // loadPCDFile 的模板参数指定点类型，返回 0 表示读取成功。
      if (pcl::io::loadPCDFile<PointType>(entry.path().string(), *tmp_cloud) == 0) {
        *merged_map += *tmp_cloud;
        count++;
        // LOG(INFO) << GREEN << " ---> Merged: " << entry.path().filename().string() 
        //           << "   size: " << tmp_cloud->size() << RESET;
      } else {
        LOG(WARNING) << RED << " ---> Failed to load: " << entry.path().string() << RESET;
      }
    }
  }

  LOG(INFO) << YELLOW << " ---> Total merged fragments: " << count << RESET;

  // 输出点云是值对象。打开过滤时，用地图导出专用的体素边长做三轴降采样。
  PointCloudType filtered_map;

  if(g_if_filter){
    LOG(INFO) << YELLOW << " ---> Downsampling merged map before final save..." << RESET;
    pcl::VoxelGrid<PointType> voxel_filter;
    voxel_filter.setLeafSize(g_map_ds_size, g_map_ds_size, g_map_ds_size);
    
    voxel_filter.setInputCloud(merged_map);
    voxel_filter.filter(filtered_map);
  }else{
    LOG(INFO) << YELLOW << " ---> Not Downsampling merged map before final save..." << RESET;
    // 复制合并结果到输出对象，供后面统一设置格式和保存。
    filtered_map = *merged_map;
  }
  
  // PCL 用 height=1 表示无组织点云，width 为总点数。is_dense=false 表示不保证坐标全为有限值。
  if (filtered_map.size() > 0) {
    filtered_map.width = filtered_map.size();
    filtered_map.height = 1;
    filtered_map.is_dense = false;
  }

  // 以二进制格式写出完整前端地图。
  pcl::io::savePCDFileBinary(output_map_name, filtered_map);

  LOG(INFO) << GREEN << " ---> Final map saved to: " << output_map_name << RESET;
  LOG(INFO) << GREEN << " ---> Final map size: " << filtered_map.size() << RESET;
}


void DimaLIO::saveMap(){
  // 关闭前端地图保存时直接返回。正间隔模式需要先保存内存里的最后一批点。
  if(!g_save_map) return;
  if(g_pcd_save_interval > 0){
    LOG(INFO) << YELLOW << " ---> Saving last cace ... " << RESET;
    if (point_map_->size() > 0) {
      // 给未达到一整个分片的尾部点云分配下一个编号。
      pcd_index_++;
      std::string map_name(std::string(g_save_map_dir + "/PCD/scans_") + std::to_string(pcd_index_) +
                                 std::string(".pcd"));
      LOG(INFO) << GREEN << " ---> current scan saved to /PCD/scans_" << pcd_index_ << "  size:  " << point_map_->size() << RESET;
      // 写完尾段后清空内存，下一步从磁盘上统一读取分片。
      pcl::io::savePCDFileBinary(map_name, *point_map_);
      point_map_->clear();
    }
    LOG(INFO) << GREEN << " ---> Save last cace success. " << RESET;
    LOG(INFO) << YELLOW << " ---> Process cace map ... " << RESET;
    // 把此前分片和刚写的尾段合并，完成后返回。
    ProcessCaceMap();
    LOG(INFO) << GREEN << " ---> Process cace map success. " << RESET;
    return;
  }

  // 其余情况直接处理内存中的点云。此分支会用地图体素边长做一次最终降采样。
  LOG(INFO) << YELLOW << " ---> Saving map..... " << RESET;
  if(!point_map_->empty()){
    // 目标文件由保存目录与地图名拼成。滤波结果写到独立的局部点云。
    std::string map_name = g_save_map_dir + "/" + g_map_name;
    LOG(INFO) << YELLOW << " ---> Save map to: " << map_name << RESET;
    pcl::VoxelGrid<PointType> voxel_fliter;
    PointCloudType latst_map;
    voxel_fliter.setInputCloud(point_map_);
    // PCL 的 setLeafSize() 分别接收 X、Y、Z 三轴的体素边长，此处三个方向相同。
    voxel_fliter.setLeafSize(g_map_ds_size, g_map_ds_size, g_map_ds_size);
    voxel_fliter.filter(latst_map);
    // 非空时将结果标为无组织点云，然后写入配置的 PCD 路径。
    if(latst_map.size() > 0){
      latst_map.width = latst_map.size();
      latst_map.height = 1;
      latst_map.is_dense = false;
    }
    pcl::io::savePCDFileBinary(map_name, latst_map);
    LOG(INFO) << GREEN << " ---> Save map success. File: " << map_name << RESET;
    LOG(INFO) << GREEN << " ---> Map size: " << latst_map.size() << RESET;
  }
}


inline double get_cpu_time_seconds() {
  // &usage 取结构体地址，供 getrusage() 写入当前进程的资源使用统计。
  // 用户态和内核态 CPU 用时各有秒和微秒两部分，统一换算成秒后相加。
  struct rusage usage;
  getrusage(RUSAGE_SELF, &usage);
  return usage.ru_utime.tv_sec + usage.ru_utime.tv_usec / 1e6 +
         usage.ru_stime.tv_sec + usage.ru_stime.tv_usec / 1e6;
}


void DimaLIO::Propagation_Undistort(){
  // 清空上一帧的预测轨迹，再把预测前的滤波器状态作为时间序列起点。
  // emplace_back() 在向量尾部构造元素，这里保存 GetDynamicState() 返回的状态。
  propagate_states_.clear();
  propagate_states_.emplace_back(kf_->GetDynamicState());
  // 给 ESKF 设置本帧观测时间上界。Predict() 沿 IMU 样本传播位姿、速度和协方差。
  kf_->SetObsTime(measures_.lidar.end_time);
  for (auto &imu : measures_.imu) {
    kf_->Predict(imu);
    // 记录该次调用后的时间、位姿和运动量，供逐点插值使用。
    propagate_states_.emplace_back(kf_->GetDynamicState());
  }

  // TLI_R 和 TLI_t 分别是输入点云到 IMU 的外参旋转和平移。
  // 函数内的 static const 在第一次执行到此处时取值，后续调用复用。
  static const M3 TLI_R = g_lidar_imu.R_;
  static const V3 TLI_t = g_lidar_imu.t_;
  // 使用最后可用的预测位姿作为整帧参考。同步取出的最后一个 IMU 样本可能早于扫描结束。
  const SE3 T_end = kf_->GetSE3();
  // 旋转矩阵的逆等于转置。把平移单独存下来供每个点计算相对位移。
  const M3  R_inv = T_end.R_.transpose();
  const V3  T_end_t = T_end.t_;
  // 扫描起始时刻与点内时间偏移相加才是点的采集时刻，时间单位为秒。
  const double start_time = measures_.lidar.start_time;
  auto& raw_pc = measures_.lidar.pc;

  // 先把输出分配到与输入同样的长度，避免并行处理中对容器扩容。
  std::size_t ptsize = raw_pc->points.size();
  scan_undistort_full_->resize(ptsize); 

  // IMU 轨迹只读，每个并行区间处理各自的点。Lambda 内部的临时向量由本次调用独占。
  tbb::parallel_for(
  tbb::blocked_range<size_t>(0, ptsize),
  [&](const tbb::blocked_range<size_t>& r) {
    M3 R_h, R_t; V3 p_h, v_h, acc_t, w_t;
    for (size_t idx = r.begin(); idx < r.end(); ++idx) {  
      // pt_full 引用输出点，pt 是输入点的只读引用。强度原样传递，只校正坐标。
      auto& pt_full = scan_undistort_full_->points[idx];
      const auto& pt = raw_pc->points[idx];
      pt_full.intensity = pt.intensity;
      // 点时间超过最后一个预测状态时，只应用固定外参。continue 跳过该点的运动插值。
      double query_time = start_time + pt.offset_time;
      if (query_time > propagate_states_.back().time) {
        // 即使缺少该时刻的运动估计，也要把坐标从输入点云系转换成 IMU 系。
        V3 raw(pt.x, pt.y, pt.z);
        V3 eigen_point = TLI_R * raw + TLI_t;
        pt_full.x = eigen_point[0];
        pt_full.y = eigen_point[1];
        pt_full.z = eigen_point[2];
        continue;
      }
      // 从序列起点找包住点时间的一对相邻状态，条件是左端 < 点时间 <= 右端。
      // std::next() 得到后一个迭代器，-> 访问该状态的字段，break 结束当前查找。
      // 此段依赖预测序列为点时间提供有效的相邻状态，并且两端有非零时间差。
      auto match_iter = propagate_states_.begin();
      for (auto iter = propagate_states_.begin(); iter != propagate_states_.end(); ++iter) {
        auto next_iter = std::next(iter);
        if (iter->time < query_time && next_iter->time >= query_time) {
          match_iter = iter;
          break;
        }
      }
      // dt 是两状态间隔，tau 是点距左端状态的时间，s=tau/dt 是姿态插值比例。
      auto match_iter_n = std::next(match_iter);
      double dt = match_iter_n->time - match_iter->time;
      double tau = query_time - match_iter->time;
      double s   = tau / dt;
      // 取两端姿态和左端位置、速度。右端状态的世界系加速度用于运动模型。
      R_h = match_iter->R;
      R_t = match_iter_n->R;
      p_h = match_iter->p;
      v_h = match_iter->v;
      acc_t = match_iter_n->a;
      // 这里也读出右端角速度，但下面的姿态插值使用两端旋转。
      w_t = match_iter_n->w;
      // 例如两端是 40 ms 和 45 ms，点在 42 ms 时，SLERP 比例为 0.4。
      // SLERP 沿四元数球面插值姿态。位置按这一小段时间内的恒加速度模型估算。
      M3 R_i = Quat(R_h).slerp(s, Quat(R_t)).toRotationMatrix();
      V3 p_i = p_h + v_h * tau + 0.5 * acc_t * tau * tau;
      // p_i 和帧末平移都在世界系表达，两者相减得到帧末原点到采样时刻原点的位移。
      V3 t_ei = p_i - T_end_t;
      V3 raw(pt.x, pt.y, pt.z);
      // 三次变换依次为输入点云 → 采样时刻的 IMU → 世界 → 参考时刻的 IMU。
      // 写成位姿组合即 p_ref = inverse(T_WI_ref) * T_WI_i * T_IL * p_raw。
      V3 eigen_point = R_inv * (R_i * (TLI_R * raw + TLI_t) + t_ei);
      // 将 Eigen 向量的三个分量写回 PCL 点，保留原来的点索引。
      pt_full.x = eigen_point[0];
      pt_full.y = eigen_point[1];
      pt_full.z = eigen_point[2];
    }
  });
}


void DimaLIO::DownSample(){
  // 每个体素保留最接近体素中心的原始点，减少近邻搜索和地图插入的点数。
  // 输入是完整去畸变点云，输出到单独的降采样缓存。
  voxel_grid_fliter_.setInputCloud(scan_undistort_full_);
  voxel_grid_fliter_.filter(ds_undistort_);
}


// 每个线程独立累加观测方程和诊断量，等并行处理结束后再归并。
// 6 个未知量按旋转增量在前、平移增量在后排列，矩阵和残差统计使用双精度。
struct ThreadACC{
  // HTVH 是观测信息矩阵，HTVr 是带权残差形成的右端项。
  M6d HTVH = M6d::Zero();
  V6d HTVr = V6d::Zero();
  // 候选点有足够的近邻。内点还需要通过平面拟合和残差阈值检查。
  std::size_t candidate_points = 0;
  std::size_t inlier_points = 0;
  // 分别累加 |残差| 和残差²，后续求平均绝对误差和均方根误差。
  double absolute_residual_sum = 0.0;
  double squared_residual_sum = 0.0;
  // 冒号后的构造函数初始化列表直接构造矩阵和向量成员。
  ThreadACC(): HTVH(M6d::Zero()), HTVr(V6d::Zero()) {}
};


void DimaLIO::Observe(){
  // 使用一帧降采样后的点，点坐标仍在最后可用预测位姿对应的 IMU 坐标系。
  size_t ptsize = ds_undistort_->size();
  
  // 静态向量跨调用复用已分配空间。resize() 让两组缓存与当前扫描点数一致。
  static std::vector<float> _lengths;
  points_body_v3_.resize(ptsize);
  _lengths.resize(ptsize);

  // 第一轮所有点都参加近邻搜索。iota 从 0 开始依次写入原始点下标。
  effect_knn_num_ = ptsize;
  std::iota(effect_knn_idxs_.begin(), effect_knn_idxs_.begin() + ptsize, 0);

  for(size_t i = 0; i < ptsize; ++i){
    // 提前把 PCL 点转换成滤波使用的向量，并缓存模长，避免每轮迭代重复计算。
    const auto& point_body_pcl = ds_undistort_->points[i];
    points_body_v3_[i] = V3(point_body_pcl.x, point_body_pcl.y, point_body_pcl.z);
    _lengths[i] = points_body_v3_[i].norm();
  }

  // 恢复体素近邻搜索允许访问的最大分组，再清零本帧的诊断累计量。
  ivox_->reset_max_group();
  match_candidate_points_ = 0;
  match_inlier_points_ = 0;
  match_absolute_residual_sum_ = 0.0;
  match_squared_residual_sum_ = 0.0;
  match_observation_iterations_ = 0;

  // UpdateObserve 每轮把当前位姿交给 Lambda。通过 M6& 和 V6& 回填本轮的方程。
  // [&, this] 的含义是局部变量默认按引用捕获，同时显式捕获当前对象指针。
  // 点云约束直接作用于 6 维位姿。ESKF 还会结合 IMU 预测与 18 维状态协方差，
  // 一起修正姿态、位置、速度、陀螺仪零偏、加速度计零偏和重力。
  kf_->UpdateObserve([&, this](const ESKF::KFState &kf_state, M6 &HTVH, V6 &HTVr) {
    // 取本轮估计的 IMU 到世界位姿。旋转转置将在下面用于把世界系法向转回 IMU 系。
    const SE3 pose = kf_state.pose;
    const bool need_converge = kf_state.need_converge;
    const M3d R_transpose = (pose.R_.transpose()).cast<double>();

    // local() 为当前线程返回独有的累加器引用，各线程不必争用同一矩阵。
    tbb::enumerable_thread_specific<ThreadACC> tls_acc;

    tbb::parallel_for(
      tbb::blocked_range<size_t>(0, effect_knn_num_),
      [&](const tbb::blocked_range<size_t>& r) {
        // 每个任务复用一个保存至多 5 个邻点的容器，处理下一点前重置。
        KNNHeapType top_K;
        auto& local_acc = tls_acc.local();
        for (size_t r_s = r.begin(); r_s < r.end(); ++r_s) {
          // r_s 是候选列表的位置，idx 才是扫描里的点下标。pose * point 将该点变到世界系。
          int idx = effect_knn_idxs_[r_s];
          V3& point_body = points_body_v3_[idx];
          V3 point_world = pose * point_body;

          // ESKF 的前三轮会重新搜索近邻，第四轮起复用已有的平面参数。
          // need_converge 在此决定是否重搜。提前退出另由滤波器按增量阈值判断。
          if(!need_converge){
            top_K.reset();
            ivox_->getTopK(point_world, top_K);
            if(top_K.count < 4){
              // 邻点不足时同时清除两类掩码，跳过该点，也不再参加下一轮重搜。
              effect_mask_[idx] = false;
              effect_knn_mask_[idx] = false;
              continue;
            }
            local_acc.candidate_points++;
            // 两个掩码分开记录邻点数量是否足够，以及平面拟合和残差检查是否通过。
            effect_knn_mask_[idx] = true;
            effect_mask_[idx] = calc_plane_coeff(top_K.count, top_K.points_, abcd_vec_[idx]);
          } else {
            // 复用阶段遍历已压紧的候选列表，沿用已有的邻点筛选结果。
            local_acc.candidate_points++;
          }

          // 平面无效时跳过。复用阶段也会跳过之前已被残差检查淘汰的点。
          if(!effect_mask_[idx]) continue;

          auto& abcd = abcd_vec_[idx];
          // 用当前位姿对应的世界点重新计算带符号距离，并更新有效掩码。
          scalar error;
          effect_mask_[idx] = compute_error(abcd, point_world, _lengths[idx], error);
          if(!effect_mask_[idx]) continue;

          // 只统计通过两级检查的点。static_cast 显式统一残差统计的精度。
          local_acc.inlier_points++;
          const double error_d = static_cast<double>(error);
          local_acc.absolute_residual_sum += std::abs(error_d);
          local_acc.squared_residual_sum += error_d * error_d;
          
          {
            // 设世界点 p_w = R*p_i + t，平面残差 e = n_w.dot(p_w) + d。
            // 把单位法向 n_w 乘 R 的转置，得到用于旋转导数的 IMU 系法向。
            V3d normvec(abcd[0], abcd[1], abcd[2]);
            V3d nb = R_transpose * normvec;
            V3d point_body_d = point_body.cast<double>();
            // head<3>() 和 tail<3>() 分别取向量的前三项和后三项。
            // 旋转使用右乘小量 R*Exp(dtheta)，其导数为 p_i × (R^T*n_w)。
            // 平移增量直接加在世界系的 t 上，其导数就是 n_w。
            V6d J;
            J.head<3>() = point_body_d.cross(nb);
            J.tail<3>() = normvec;
      
            // J 在这里是列向量。外积 J*J^T 构成 6×6 信息项，固定观测权重为 1000。
            // 右端取负号，是因为线性化后希望 J^T*dx 抵消当前残差。
            local_acc.HTVH += J * 1000 * J.transpose();
            local_acc.HTVr -= J * 1000 * error;
          }
        }
    });

    // parallel_for 返回后各线程已完成，可以从零开始汇总矩阵、向量和统计量。
    M6d sum_HTVH = M6d::Zero();
    V6d sum_HTVr = V6d::Zero();
    std::size_t sum_candidate_points = 0;
    std::size_t sum_inlier_points = 0;
    double sum_absolute_residual = 0.0;
    double sum_squared_residual = 0.0;
    // 逐个读取已建立的线程累加器，对应元素直接相加。
    for(const auto& local_acc : tls_acc){
      sum_HTVH += local_acc.HTVH;
      sum_HTVr += local_acc.HTVr;
      // 这里合并未归一化的点数和残差和，平均值留到整帧点数确定后计算。
      sum_candidate_points += local_acc.candidate_points;
      sum_inlier_points += local_acc.inlier_points;
      sum_absolute_residual += local_acc.absolute_residual_sum;
      sum_squared_residual += local_acc.squared_residual_sum;
    }
    // 只在汇总完成后转为滤波器使用的 scalar 类型，再由引用返回。
    HTVH = sum_HTVH.cast<scalar>();
    HTVr = sum_HTVr.cast<scalar>();

    // 每次覆盖本轮数值，所以对外发布的是最后一次观测迭代的统计。
    // 迭代次数单独累加，用来说明本帧实际做了几轮观测。
    match_candidate_points_ = sum_candidate_points;
    match_inlier_points_ = sum_inlier_points;
    match_absolute_residual_sum_ = sum_absolute_residual;
    match_squared_residual_sum_ = sum_squared_residual;
    match_observation_iterations_++;

    // 此 return 只结束当前 Lambda。外层 ESKF 是否继续迭代由它自己决定。
    if(need_converge) return;

    // 就地压紧下标数组，保留邻点足够的点。这里用近邻掩码而非残差掩码，
    // 以便下一轮重搜时重新拟合当前残差较大或平面不合格的候选点。
    int _effect_knn_num = 0;
    for(size_t i = 0; i < effect_knn_num_; ++i){
      int idx = effect_knn_idxs_[i];
      if(!effect_knn_mask_[idx]) continue;
      effect_knn_idxs_[_effect_knn_num] = idx;
      _effect_knn_num++;
    }

    // LOG(INFO) << "effect_knn_num_: " << effect_knn_num_ << ", _effect_knn_num: " << _effect_knn_num;
    effect_knn_num_ = _effect_knn_num;

  });

  // 此函数结束也会递增 frame_num_。stateProcess() 已经递增一次，所以该字段
  // 在常规处理期间每帧加两次，发布用的后端帧编号另有独立计数器。
  frame_num_++;
}


void DimaLIO::PublishMatchDiagnostics(
    MatchDiagnostics metrics, const SE3& pose) {
  // metrics 按值传入，下面附加位姿和发布序号只影响消息副本。pose 按只读引用传入。
  if (!g_match_diagnostics_enable) {
    return;
  }

  // 前置 ++ 先递增再取值。Eigen 的 (0)、(1)、(2) 访问平移的 XYZ 分量。
  metrics.frame_index = ++match_diagnostics_frame_index_;
  metrics.x = pose.t_(0);
  metrics.y = pose.t_(1);
  metrics.z = pose.t_(2);

  // 诊断显示使用 Z-Y-X 顺序的欧拉角，单位为弧度。clamp 将 asin 的输入限制
  // 在 [-1, 1]，避免数值舍入使其越界。atan2 同时利用两个分量判断象限。
  const auto& rotation = pose.R_;
  metrics.pitch = std::asin(std::clamp(
      -static_cast<double>(rotation(2, 0)), -1.0, 1.0));
  metrics.roll = std::atan2(
      static_cast<double>(rotation(2, 1)),
      static_cast<double>(rotation(2, 2)));
  metrics.yaw = std::atan2(
      static_cast<double>(rotation(1, 0)),
      static_cast<double>(rotation(0, 0)));

  // 交给 ROS 封装层发布匹配指标。
  data_wrapper_->pub_match_metrics(metrics);
}


MatchDiagnostics DimaLIO::PublishTrackingDiagnostics(
    double processing_time_ms) {
  // 读取匹配评分的配置。内点比例目标和残差尺度影响分数，阈值用于诊断判定或显示。
  MatchDiagnosticsConfig config;
  config.target_inlier_ratio = g_match_target_inlier_ratio;
  config.residual_scale = g_match_residual_scale;
  config.green_score = g_match_green_score;
  config.yellow_score = g_match_yellow_score;

  // 时间戳用点云采集起点，处理用时来自单调时钟。raw_points 指进入前端时的
  // 点数，已受消息回调筛点影响。uint32_t 是固定 32 位的无符号整数。
  MatchDiagnostics metrics;
  metrics.source_time = measures_.lidar.start_time;
  metrics.raw_points = static_cast<std::uint32_t>(measures_.lidar.pc->size());
  metrics.candidate_points =
      static_cast<std::uint32_t>(match_candidate_points_);
  metrics.processing_time_ms = processing_time_ms;
  metrics.observation_iterations = match_observation_iterations_;

  // 内点率以降采样点数为分母。残差绝对值和、平方和分别除以内点数，
  // 后者再开平方得到 RMSE。函数根据内点率和 RMSE 评分，再按分数判定跟踪阶段。
  FinalizeResidualMetrics(
      static_cast<std::uint32_t>(ds_undistort_->size()),
      static_cast<std::uint32_t>(match_inlier_points_),
      match_absolute_residual_sum_,
      match_squared_residual_sum_,
      config,
      metrics);
  // 可关闭对外发布。函数仍返回本帧指标，供状态回调和后端帧使用。
  if (g_match_diagnostics_enable) {
    PublishMatchDiagnostics(metrics, kf_->GetSE3());
  }
  return metrics;
}


void DimaLIO::UpdateMap() {
  // 没有降采样点就不入图。此时没有可供下一帧使用的新几何信息。
  const size_t ptsize = ds_undistort_->size();
  if (ptsize == 0) return;
  
  // 从 ESKF 取观测更新后的位姿并准备输出缓存。入图用全部降采样点，
  // 上面的内点掩码只用于建立当前帧的位姿约束。
  last_pose_ = kf_->GetSE3();
  points_world_v3_.resize(ptsize);
  
  // auto 直接推导旋转和平移的值类型。const 保证循环期间不会改动这两个副本。
  const auto R = last_pose_.R_;
  const auto t = last_pose_.t_;
  
  for (size_t i = 0; i < ptsize; ++i) {
    // 当前扫描各点用同一个修正位姿换算到世界系，遵循 p_w = R*p_i + t。
    const auto& pt = points_body_v3_[i];
    points_world_v3_[i] = R * pt + t;
  }
  
  // 插入体素地图，后续扫描以这些世界系点为近邻查询对象。
  ivox_->insert(points_world_v3_);

}


void DimaLIO::Output(){
  // 从滤波器取时间、姿态、位置和速度。里程计发布在可视化开关与限频判断之前。
  auto state = kf_->GetNavState();
  data_wrapper_->pub_odom(state);  

  // 构造 PCL 可使用的 4×4 齐次矩阵。左上是旋转，右上是平移，底行为 [0, 0, 0, 1]。
  Eigen::Matrix4f transformation = Eigen::Matrix4f::Identity();
  transformation.block<3, 3>(0, 0) = state.R.R_.cast<float>();
  transformation.block<3, 1>(0, 3) = state.p.cast<float>();

  // 智能指针持有将要发布的临时世界系点云。
  CloudPtr world_pc(new PointCloudType());
  
  if(g_visual_map){
    // 计数跨调用保留。从 -1 开始让首次调用增到 0 并通过取模判断。
    // 之后每达到 g_pub_step 帧才发布点云，提前 return 只结束 Output()。
    static int count = -1;
    count++;
    if(count % g_pub_step != 0){
      return;
    }
    count = 0;
    // 稠密显示使用全部去畸变点，另一分支使用降采样点。
    // 两种点云都通过修正位姿变到世界系，并使用滤波状态的时间戳发布。
    if(g_visual_dense){
      pcl::transformPointCloud(*scan_undistort_full_, *world_pc, transformation);
      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
    }else{
      pcl::transformPointCloud(*ds_undistort_, *world_pc, transformation);
      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
    }
  }
}

void DimaLIO::printTimeRecord(){
  // 只有启用分阶段计时，才打印 stateProcess() 中累积的耗时统计。
  if(!g_time_eva) return;
  time_record_.PrintAll();
}

} // 结束 LI2Sup 命名空间。
