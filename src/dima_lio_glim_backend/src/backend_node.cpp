#include "dima_lio_glim_backend/backend_node.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nlohmann/json.hpp>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "dima_lio/msg/backend_frame.hpp"
#include "dima_lio_glim_backend/backend_pipeline.hpp"
#include "dima_lio_glim_backend/glim_frame_adapter.hpp"
#include "dima_lio_glim_backend/keyframe_selector.hpp"
#include "dima_lio_glim_backend/pose_correction.hpp"

namespace dima_lio_glim_backend {
namespace {

constexpr double kPi = 3.14159265358979323846;
using PclPoint = pcl::PointXYZI;
using PclCloud = pcl::PointCloud<PclPoint>;

struct TimedPose {
  double stamp = 0.0;
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
};

builtin_interfaces::msg::Time TimeMessage(double stamp) {
  builtin_interfaces::msg::Time message;
  if (!std::isfinite(stamp) || stamp < 0.0) {
    return message;
  }
  const double integral = std::floor(stamp);
  const double maximum =
      static_cast<double>(std::numeric_limits<std::int32_t>::max());
  message.sec = static_cast<std::int32_t>(std::min(integral, maximum));
  message.nanosec = static_cast<std::uint32_t>(
      std::clamp(std::llround((stamp - integral) * 1e9), 0LL, 999999999LL));
  return message;
}

geometry_msgs::msg::Pose PoseMessage(const Eigen::Isometry3d &transform) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform.translation().x();
  pose.position.y = transform.translation().y();
  pose.position.z = transform.translation().z();
  const Eigen::Quaterniond rotation(transform.linear());
  pose.orientation.x = rotation.x();
  pose.orientation.y = rotation.y();
  pose.orientation.z = rotation.z();
  pose.orientation.w = rotation.w();
  return pose;
}

geometry_msgs::msg::TransformStamped
TransformMessage(const Eigen::Isometry3d &transform, const std::string &parent,
                 const std::string &child,
                 const builtin_interfaces::msg::Time &stamp) {
  geometry_msgs::msg::TransformStamped message;
  message.header.frame_id = parent;
  message.header.stamp = stamp;
  message.child_frame_id = child;
  message.transform.translation.x = transform.translation().x();
  message.transform.translation.y = transform.translation().y();
  message.transform.translation.z = transform.translation().z();
  const Eigen::Quaterniond rotation(transform.linear());
  message.transform.rotation.x = rotation.x();
  message.transform.rotation.y = rotation.y();
  message.transform.rotation.z = rotation.z();
  message.transform.rotation.w = rotation.w();
  return message;
}

std::vector<OptimizedSubmapSnapshot::TrajectoryPose>
// 把各子图保存的采样按时间整理，以同一串时间戳导出优化前后的 TUM 轨迹。
FlattenTrajectory(const std::vector<OptimizedSubmapSnapshot> &snapshots) {
  std::vector<OptimizedSubmapSnapshot::TrajectoryPose> trajectory;
  for (const auto &snapshot : snapshots) {
    trajectory.insert(trajectory.end(), snapshot.trajectory.begin(),
                      snapshot.trajectory.end());
  }
  std::sort(
      trajectory.begin(), trajectory.end(),
      [](const auto &lhs, const auto &rhs) { return lhs.stamp < rhs.stamp; });
  trajectory.erase(std::unique(trajectory.begin(), trajectory.end(),
                               [](const auto &lhs, const auto &rhs) {
                                 return std::abs(lhs.stamp - rhs.stamp) < 1e-9;
                               }),
                   trajectory.end());
  return trajectory;
}

PclCloud::Ptr
// 对每张子图应用优化后的子图到 map 变换，合并成全局点云。叶尺寸大于零时做最终降采样。
BuildMapCloud(const std::vector<OptimizedSubmapSnapshot> &snapshots,
              double voxel_size) {
  auto map = std::make_shared<PclCloud>();
  std::size_t reserve_size = 0;
  for (const auto &snapshot : snapshots) {
    reserve_size += snapshot.cloud ? snapshot.cloud->size() : 0;
  }
  map->reserve(reserve_size);

  for (const auto &snapshot : snapshots) {
    if (!snapshot.cloud || !snapshot.cloud->has_points()) {
      continue;
    }
    const bool has_intensity = snapshot.cloud->has_intensities();
    for (std::size_t i = 0; i < snapshot.cloud->size(); ++i) {
      const Eigen::Vector4d point =
          snapshot.optimized_map_pose.matrix() * snapshot.cloud->points[i];
      if (!point.head<3>().allFinite()) {
        continue;
      }
      PclPoint output;
      output.x = static_cast<float>(point.x());
      output.y = static_cast<float>(point.y());
      output.z = static_cast<float>(point.z());
      output.intensity =
          has_intensity ? static_cast<float>(snapshot.cloud->intensities[i])
                        : 0.0F;
      map->push_back(output);
    }
  }
  map->width = map->size();
  map->height = 1;
  map->is_dense = true;

  if (voxel_size <= 0.0 || map->empty()) {
    return map;
  }
  auto filtered = std::make_shared<PclCloud>();
  pcl::VoxelGrid<PclPoint> voxel_grid;
  voxel_grid.setInputCloud(map);
  voxel_grid.setLeafSize(voxel_size, voxel_size, voxel_size);
  voxel_grid.filter(*filtered);
  return filtered;
}

std::string TimestampDirectoryName() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t time = std::chrono::system_clock::to_time_t(now);
  std::tm local{};
  localtime_r(&time, &local);
  std::ostringstream stream;
  stream << std::put_time(&local, "%Y%m%d_%H%M%S");
  return stream.str();
}

std::string DefaultOutputRoot() {
  const char *home = std::getenv("HOME");
  return std::string(home ? home : "/tmp") + "/DIMA-LIO/backend_maps";
}

diagnostic_msgs::msg::KeyValue DiagnosticValue(const std::string &key,
                                               const auto &value) {
  diagnostic_msgs::msg::KeyValue output;
  output.key = key;
  std::ostringstream stream;
  stream << value;
  output.value = stream.str();
  return output;
}

void WriteTumTrajectory(
    const std::filesystem::path &path,
    const std::vector<OptimizedSubmapSnapshot::TrajectoryPose> &trajectory,
    bool optimized) {
  std::ofstream output(path);
  if (!output) {
    throw std::runtime_error("failed to open trajectory file " + path.string());
  }
  output << std::fixed << std::setprecision(9);
  for (const auto &item : trajectory) {
    const Eigen::Isometry3d &pose =
        optimized ? item.optimized_map_pose : item.original_world_pose;
    const Eigen::Quaterniond rotation(pose.linear());
    output << item.stamp << ' ' << pose.translation().x() << ' '
           << pose.translation().y() << ' ' << pose.translation().z() << ' '
           << rotation.x() << ' ' << rotation.y() << ' ' << rotation.z() << ' '
           << rotation.w() << '\n';
  }
}

} // namespace

struct BackendNode::Impl {
  // PImpl 把 ROS 句柄、配置、工作队列和发布细节藏在源文件中。构造时创建各模块并接好话题。
  explicit Impl(BackendNode &node_in) : node(node_in) {
    input_topic = node.declare_parameter<std::string>("input_topic",
                                                      "/lio/backend/frame");
    map_frame = node.declare_parameter<std::string>("map_frame", "map");
    world_frame = node.declare_parameter<std::string>("world_frame", "world");
    publish_tf = node.declare_parameter<bool>("publish_tf", true);
    require_tracking_phase =
        node.declare_parameter<bool>("require_tracking_phase", true);
    max_backend_queue = node.declare_parameter<int>("max_backend_queue", 50);

    GlimFrameAdapterConfig adapter_config;
    adapter_config.min_points = static_cast<std::size_t>(
        node.declare_parameter<int>("adapter.min_points", 300));
    adapter_config.covariance_neighbors =
        node.declare_parameter<int>("adapter.covariance_neighbors", 10);
    adapter_config.covariance_threads =
        node.declare_parameter<int>("adapter.covariance_threads", 2);
    adapter = adapter_config;

    KeyframeSelectorConfig keyframe_config;
    keyframe_config.min_translation =
        node.declare_parameter<double>("keyframe.min_translation", 0.5);
    keyframe_config.min_rotation_rad =
        node.declare_parameter<double>("keyframe.min_rotation_deg", 5.0) * kPi /
        180.0;
    keyframe_config.max_interval =
        node.declare_parameter<double>("keyframe.max_interval", 2.0);
    keyframe_config.min_points = static_cast<std::size_t>(
        node.declare_parameter<int>("keyframe.min_points", 500));
    keyframe_config.min_score =
        node.declare_parameter<double>("keyframe.min_score", 40.0);
    keyframe_config.min_speed =
        node.declare_parameter<double>("keyframe.min_speed", 0.05);
    keyframe_selector = std::make_unique<KeyframeSelector>(keyframe_config);

    BackendPipelineConfig pipeline_config;
    const std::string default_glim_config =
        ament_index_cpp::get_package_share_directory("dima_lio_glim_backend") +
        "/config/glim";
    pipeline_config.glim_config_dir = node.declare_parameter<std::string>(
        "glim_config_dir", default_glim_config);
    pipeline_config.optimization_interval_sec =
        node.declare_parameter<int>("optimization_interval_sec", 10);
    pipeline_config.max_num_keyframes =
        node.declare_parameter<int>("submap.max_num_keyframes", 20);
    pipeline_config.max_num_voxels =
        node.declare_parameter<int>("submap.max_num_voxels", 50000);
    pipeline_config.submap_target_num_points =
        node.declare_parameter<int>("submap.target_num_points", 40000);
    pipeline_config.submap_voxel_resolution =
        node.declare_parameter<double>("submap.voxel_resolution", 0.5);
    pipeline_config.enable_loop_closure =
        node.declare_parameter<bool>("loop.enable", true);
    pipeline_config.odometry_rotation_sigma =
        node.declare_parameter<double>("odometry.rotation_sigma", 0.03);
    pipeline_config.odometry_translation_sigma =
        node.declare_parameter<double>("odometry.translation_sigma", 0.15);

    auto &scan_context = pipeline_config.loop_closure.scan_context;
    scan_context.num_rings =
        node.declare_parameter<int>("loop.scan_context.num_rings", 20);
    scan_context.num_sectors =
        node.declare_parameter<int>("loop.scan_context.num_sectors", 60);
    scan_context.max_radius =
        node.declare_parameter<double>("loop.scan_context.max_radius", 80.0);
    scan_context.lidar_height =
        node.declare_parameter<double>("loop.scan_context.lidar_height", 2.0);
    scan_context.exclude_recent =
        node.declare_parameter<int>("loop.scan_context.exclude_recent", 8);
    scan_context.num_candidates =
        node.declare_parameter<int>("loop.scan_context.num_candidates", 5);
    scan_context.search_ratio =
        node.declare_parameter<double>("loop.scan_context.search_ratio", 0.1);
    scan_context.distance_threshold = node.declare_parameter<double>(
        "loop.scan_context.distance_threshold", 0.2);

    auto &verification = pipeline_config.loop_closure.verification;
    verification.voxel_leaf_size = node.declare_parameter<double>(
        "loop.verification.voxel_leaf_size", 0.5);
    verification.max_correspondence_distance = node.declare_parameter<double>(
        "loop.verification.max_correspondence_distance", 3.0);
    verification.max_iterations =
        node.declare_parameter<int>("loop.verification.max_iterations", 64);
    verification.fitness_threshold = node.declare_parameter<double>(
        "loop.verification.fitness_threshold", 0.3);
    verification.min_inlier_ratio = node.declare_parameter<double>(
        "loop.verification.min_inlier_ratio", 0.35);
    verification.max_translation_correction = node.declare_parameter<double>(
        "loop.verification.max_translation_correction", 8.0);
    verification.max_rotation_correction_rad =
        node.declare_parameter<double>(
            "loop.verification.max_rotation_correction_deg", 45.0) *
        kPi / 180.0;
    verification.min_points = static_cast<std::size_t>(
        node.declare_parameter<int>("loop.verification.min_points", 200));
    pipeline_config.loop_closure.rotation_sigma =
        node.declare_parameter<double>("loop.factor.rotation_sigma", 0.08);
    pipeline_config.loop_closure.translation_sigma =
        node.declare_parameter<double>("loop.factor.translation_sigma", 0.25);
    pipeline_config.loop_closure.robust_kernel_scale =
        node.declare_parameter<double>("loop.factor.robust_kernel_scale", 1.0);

    PoseCorrectionSmootherConfig smoother_config;
    smoother_config.time_constant =
        node.declare_parameter<double>("correction.time_constant", 0.5);
    smoother_config.max_translation_jump =
        node.declare_parameter<double>("correction.max_translation_jump", 10.0);
    smoother_config.max_rotation_jump_rad =
        node.declare_parameter<double>("correction.max_rotation_jump_deg",
                                       90.0) *
        kPi / 180.0;
    correction_smoother =
        std::make_unique<PoseCorrectionSmoother>(smoother_config);

    output_period =
        node.declare_parameter<double>("publish.output_period_sec", 0.5);
    map_period = node.declare_parameter<double>("publish.map_period_sec", 2.0);
    preview_voxel_size =
        node.declare_parameter<double>("publish.map_voxel_size", 0.35);
    output_root = node.declare_parameter<std::string>("save.output_root",
                                                      DefaultOutputRoot());
    save_voxel_size =
        node.declare_parameter<double>("save.map_voxel_size", 0.25);
    auto_save_on_shutdown =
        node.declare_parameter<bool>("save.auto_on_shutdown", true);

    pipeline = std::make_unique<BackendPipeline>(pipeline_config);
    tf_broadcaster = std::make_unique<tf2_ros::TransformBroadcaster>(node);

    optimized_path_publisher = node.create_publisher<nav_msgs::msg::Path>(
        "/lio/backend/optimized_path", rclcpp::QoS(1).transient_local());
    frontend_path_publisher = node.create_publisher<nav_msgs::msg::Path>(
        "/lio/backend/frontend_path", rclcpp::QoS(1).transient_local());
    map_publisher = node.create_publisher<sensor_msgs::msg::PointCloud2>(
        "/lio/backend/map", rclcpp::QoS(1).transient_local().reliable());
    loop_publisher =
        node.create_publisher<visualization_msgs::msg::MarkerArray>(
            "/lio/backend/loop_markers", rclcpp::QoS(1).transient_local());
    status_publisher =
        node.create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
            "/lio/backend/status", 10);
    raw_correction_publisher =
        node.create_publisher<geometry_msgs::msg::TransformStamped>(
            "/lio/backend/map_to_world_raw", 10);
    smoothed_correction_publisher =
        node.create_publisher<geometry_msgs::msg::TransformStamped>(
            "/lio/backend/map_to_world", 10);

    input_group = node.create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    output_group = node.create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    save_group = node.create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    rclcpp::SubscriptionOptions subscription_options;
    subscription_options.callback_group = input_group;
    // 订阅前端 BackendFrame，处理定时器转发已完成子图，其他定时器分别发布状态和地图。
    frame_subscription = node.create_subscription<dima_lio::msg::BackendFrame>(
        input_topic, rclcpp::SensorDataQoS().keep_last(5),
        [this](const dima_lio::msg::BackendFrame::SharedPtr message) {
          onFrame(*message);
        },
        subscription_options);

    pump_timer = node.create_wall_timer(
        std::chrono::milliseconds(20), [this] { pump(); }, input_group);
    output_timer = node.create_wall_timer(
        std::chrono::duration<double>(std::max(0.1, output_period)),
        [this] { publishOutputs(); }, output_group);
    map_timer = node.create_wall_timer(
        std::chrono::duration<double>(std::max(0.25, map_period)),
        [this] { publishMap(); }, output_group);
    save_service = node.create_service<std_srvs::srv::Trigger>(
        "/lio/backend/save_map",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          std::string path;
          response->success = saveBackend(&path);
          response->message = response->success ? path : lastSaveError();
        },
        rmw_qos_profile_services_default, save_group);

    last_correction_update = std::chrono::steady_clock::now();
    RCLCPP_INFO(node.get_logger(),
                "GLIM backend ready: input=%s, output_root=%s",
                input_topic.c_str(), output_root.c_str());
  }

  ~Impl() { shutdown(); }

  // ROS 回调入口。先做状态、负载与消息校验，再把合格帧交给关键帧选择器。
  void onFrame(const dima_lio::msg::BackendFrame &message) {
    ++input_frames;
    {
      std::lock_guard<std::mutex> lock(state_mutex);
      last_input_stamp = message.header.stamp;
    }

    // 开启阶段约束时允许 TRACKING 和 DEGRADED，具体质量仍由后面的匹配分数门槛约束。
    if (require_tracking_phase && message.tracking_phase != 2 &&
        message.tracking_phase != 3) {
      ++phase_rejections;
      return;
    }
    // 子图线程积压达到上限时丢弃输入，避免高速回放导致队列持续增长。
    if (pipeline->subMappingWorkload() >= max_backend_queue) {
      ++overload_drops;
      return;
    }

    std::string conversion_error;
    // 适配器把 ROS 点云和姿态转换成 GLIM 需要的格式，并为点估计局部协方差。
    auto conversion = ConvertBackendFrame(message, adapter, &conversion_error);
    if (!conversion) {
      ++invalid_frames;
      RCLCPP_WARN_THROTTLE(node.get_logger(), *node.get_clock(), 5000,
                           "Backend frame rejected: %s",
                           conversion_error.c_str());
      return;
    }

    const auto &frame = conversion->frame;
    // 关键帧条件使用与上一次接收关键帧的相对运动，另外要求点数、分数和时间有效。
    const auto decision = keyframe_selector->evaluate(
        frame->stamp, frame->T_world_sensor(), frame->frame->size(),
        message.match_score, frame->v_world_imu.norm());
    if (!decision.accepted()) {
      ++keyframe_rejections;
      return;
    }

    try {
      // 合格帧送入异步子图队列。前端位姿另存一份，供后端轨迹对照。
      pipeline->insertFrame(frame);
      ++accepted_keyframes;
      std::lock_guard<std::mutex> lock(state_mutex);
      frontend_trajectory.push_back({frame->stamp, frame->T_world_sensor()});
    } catch (const std::exception &error) {
      setError(error.what());
      RCLCPP_ERROR(node.get_logger(), "Backend insert failed: %s",
                   error.what());
    }
  }

  // 定时把已完成子图从局部线程取出，交给回环验证和全局位姿图。
  void pump() {
    try {
      completed_submaps += pipeline->pump();
    } catch (const std::exception &error) {
      setError(error.what());
      RCLCPP_ERROR(node.get_logger(), "Backend pump failed: %s", error.what());
    }
  }

  void publishOutputs() {
    publishPaths();
    publishCorrection();
    publishLoopMarkers();
    publishStatus();
  }

  // 用优化快照发布两条路径，对照优化前 world 轨迹与优化后 map 轨迹。
  void publishPaths() {
    std::vector<TimedPose> frontend;
    builtin_interfaces::msg::Time stamp;
    {
      std::lock_guard<std::mutex> lock(state_mutex);
      frontend = frontend_trajectory;
      stamp = last_input_stamp;
    }

    nav_msgs::msg::Path frontend_path;
    frontend_path.header.frame_id = world_frame;
    frontend_path.header.stamp = stamp;
    frontend_path.poses.reserve(frontend.size());
    for (const auto &item : frontend) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = world_frame;
      pose.header.stamp = TimeMessage(item.stamp);
      pose.pose = PoseMessage(item.pose);
      frontend_path.poses.push_back(std::move(pose));
    }
    frontend_path_publisher->publish(frontend_path);

    const auto trajectory = FlattenTrajectory(pipeline->optimizedSubmaps());
    nav_msgs::msg::Path optimized_path;
    optimized_path.header.frame_id = map_frame;
    optimized_path.header.stamp = stamp;
    optimized_path.poses.reserve(trajectory.size());
    for (const auto &item : trajectory) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header.frame_id = map_frame;
      pose.header.stamp = TimeMessage(item.stamp);
      pose.pose = PoseMessage(item.optimized_map_pose);
      optimized_path.poses.push_back(std::move(pose));
    }
    optimized_path_publisher->publish(optimized_path);
  }

  // 同一子图在 map 和 world 中各有一个位姿。两者相乘求得 map 到 world 的 TF。
  void publishCorrection() {
    const auto snapshots = pipeline->optimizedSubmaps();
    if (snapshots.empty()) {
      return;
    }
    const auto target = ComputeMapToWorld(snapshots.back().optimized_map_pose,
                                          snapshots.back().original_world_pose);
    if (!target) {
      ++correction_rejections;
      return;
    }

    builtin_interfaces::msg::Time stamp;
    {
      std::lock_guard<std::mutex> lock(state_mutex);
      stamp = last_input_stamp;
    }
    const auto raw = TransformMessage(*target, map_frame, world_frame, stamp);
    raw_correction_publisher->publish(raw);

    // 依据实际发布间隔平滑对外 TF，原始修正另有话题。
    const auto now = std::chrono::steady_clock::now();
    const double dt =
        std::chrono::duration<double>(now - last_correction_update).count();
    last_correction_update = now;
    const auto smoothed = correction_smoother->update(*target, dt);
    if (!smoothed) {
      ++correction_rejections;
      return;
    }
    const auto output =
        TransformMessage(*smoothed, map_frame, world_frame, stamp);
    smoothed_correction_publisher->publish(output);
    if (publish_tf) {
      tf_broadcaster->sendTransform(output);
    }
  }

  // 取得优化快照后，按当前子图位姿重新合并并发布预览点云。
  void publishMap() {
    const auto snapshots = pipeline->optimizedSubmaps();
    const std::uint64_t loops = pipeline->injectedLoopCount();
    if (snapshots.empty() ||
        (snapshots.size() == last_map_submaps && loops == last_map_loops)) {
      return;
    }

    const auto cloud = BuildMapCloud(snapshots, preview_voxel_size);
    sensor_msgs::msg::PointCloud2 message;
    pcl::toROSMsg(*cloud, message);
    message.header.frame_id = map_frame;
    {
      std::lock_guard<std::mutex> lock(state_mutex);
      message.header.stamp = last_input_stamp;
    }
    map_publisher->publish(message);
    published_map_points = cloud->size();
    last_map_submaps = snapshots.size();
    last_map_loops = loops;
  }

  // 把已注入位姿图的回环边绘为标记，用于检查约束对应的子图位置。
  void publishLoopMarkers() {
    const auto snapshots = pipeline->optimizedSubmaps();
    const auto loops = pipeline->injectedLoops();
    std::map<int, Eigen::Vector3d> positions;
    for (const auto &snapshot : snapshots) {
      positions[snapshot.id] = snapshot.optimized_map_pose.translation();
    }

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = map_frame;
    {
      std::lock_guard<std::mutex> lock(state_mutex);
      marker.header.stamp = last_input_stamp;
    }
    marker.ns = "verified_loops";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.18;
    marker.color.r = 1.0F;
    marker.color.g = 0.2F;
    marker.color.b = 0.65F;
    marker.color.a = 1.0F;
    for (const auto &loop : loops) {
      const auto candidate = positions.find(loop.candidate_id);
      const auto query = positions.find(loop.query_id);
      if (candidate == positions.end() || query == positions.end()) {
        continue;
      }
      geometry_msgs::msg::Point start;
      start.x = candidate->second.x();
      start.y = candidate->second.y();
      start.z = candidate->second.z();
      geometry_msgs::msg::Point finish;
      finish.x = query->second.x();
      finish.y = query->second.y();
      finish.z = query->second.z();
      marker.points.push_back(start);
      marker.points.push_back(finish);
    }
    visualization_msgs::msg::MarkerArray array;
    array.markers.push_back(std::move(marker));
    loop_publisher->publish(array);
  }

  // 发布关键帧筛选、队列负载、回环与保存状态，供上层判断进度。
  void publishStatus() {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = node.now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "DIMA-LIO GLIM backend";
    status.hardware_id = "dual_mid360";

    const std::string error = currentError();
    if (!error.empty()) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = error;
    } else if (input_frames == 0) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      status.message = "waiting for /lio/backend/frame";
    } else {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      status.message = "running";
    }

    const auto loop_stats = pipeline->loopClosureStats();
    status.values = {
        DiagnosticValue("input_frames", input_frames.load()),
        DiagnosticValue("accepted_keyframes", accepted_keyframes.load()),
        DiagnosticValue("invalid_frames", invalid_frames.load()),
        DiagnosticValue("phase_rejections", phase_rejections.load()),
        DiagnosticValue("keyframe_rejections", keyframe_rejections.load()),
        DiagnosticValue("overload_drops", overload_drops.load()),
        DiagnosticValue("submaps", pipeline->submapCount()),
        DiagnosticValue("submap_queue", pipeline->subMappingWorkload()),
        DiagnosticValue("global_queue", pipeline->globalMappingWorkload()),
        DiagnosticValue("scan_context_descriptors", loop_stats.descriptors),
        DiagnosticValue("loop_candidates", loop_stats.candidates),
        DiagnosticValue("loops_accepted", loop_stats.accepted),
        DiagnosticValue("loops_rejected", loop_stats.rejected),
        DiagnosticValue("loop_factors_injected", pipeline->injectedLoopCount()),
        DiagnosticValue("last_loop_fitness", loop_stats.last_fitness),
        DiagnosticValue("last_loop_inlier_ratio", loop_stats.last_inlier_ratio),
        DiagnosticValue("published_map_points", published_map_points.load()),
        DiagnosticValue("correction_rejections", correction_rejections.load()),
    };
    array.status.push_back(std::move(status));
    status_publisher->publish(array);
  }

  // 使用互斥锁串行化保存调用，从已经优化完成的子图快照生成一组地图产物。
  bool saveBackend(std::string *saved_path) {
    std::lock_guard<std::mutex> save_lock(save_mutex);
    try {
      const auto snapshots = pipeline->optimizedSubmaps();
      if (snapshots.empty()) {
        setSaveError("no completed submaps to save");
        return false;
      }

      std::filesystem::create_directories(output_root);
      std::filesystem::path destination =
          std::filesystem::path(output_root) /
          ("glim_backend_" + TimestampDirectoryName());
      for (int suffix = 1; std::filesystem::exists(destination); ++suffix) {
        destination = std::filesystem::path(output_root) /
                      ("glim_backend_" + TimestampDirectoryName() + "_" +
                       std::to_string(suffix));
      }
      // 先写到临时目录，再整体重命名为最终目录，避免上层拾取只写了一部分的结果。
      const std::filesystem::path temporary = destination.string() + ".tmp";
      std::filesystem::create_directories(temporary);

      const auto map = BuildMapCloud(snapshots, save_voxel_size);
      if (map->empty() || pcl::io::savePCDFileBinary(
                              (temporary / "map.pcd").string(), *map) != 0) {
        throw std::runtime_error("failed to write optimized map.pcd");
      }

      // 同一快照保存优化前后轨迹，同时保留 GLIM 图数据，便于计算每个子图的修正。
      const auto trajectory = FlattenTrajectory(snapshots);
      WriteTumTrajectory(temporary / "trajectory_optimized.tum", trajectory,
                         true);
      WriteTumTrajectory(temporary / "trajectory_frontend.tum", trajectory,
                         false);
      pipeline->save((temporary / "glim").string());

      const auto loop_stats = pipeline->loopClosureStats();
      nlohmann::json loop_constraints = nlohmann::json::array();
      for (const auto &loop : pipeline->injectedLoops()) {
        std::vector<double> matrix;
        matrix.reserve(16);
        for (int row = 0; row < 4; ++row) {
          for (int column = 0; column < 4; ++column) {
            matrix.push_back(loop.candidate_T_query.matrix()(row, column));
          }
        }
        loop_constraints.push_back({
            {"candidate_id", loop.candidate_id},
            {"query_id", loop.query_id},
            {"candidate_T_query_row_major", matrix},
            {"scan_context_distance", loop.scan_context_distance},
            {"fitness", loop.fitness},
            {"inlier_ratio", loop.inlier_ratio},
        });
      }
      std::ofstream loop_file(temporary / "loop_constraints.json");
      loop_file << std::setw(2) << loop_constraints << '\n';
      if (!loop_file) {
        throw std::runtime_error("failed to write loop constraints");
      }

      nlohmann::json summary = {
          {"map_frame", map_frame},
          {"world_frame", world_frame},
          {"submaps", snapshots.size()},
          {"map_points", map->size()},
          {"input_frames", input_frames.load()},
          {"accepted_keyframes", accepted_keyframes.load()},
          {"scan_context_descriptors", loop_stats.descriptors},
          {"loop_candidates", loop_stats.candidates},
          {"loops_accepted", loop_stats.accepted},
          {"loops_rejected", loop_stats.rejected},
          {"loop_factors_injected", pipeline->injectedLoopCount()},
      };
      std::ofstream summary_file(temporary / "backend_summary.json");
      summary_file << std::setw(2) << summary << '\n';
      if (!summary_file) {
        throw std::runtime_error("failed to write backend summary");
      }

      std::filesystem::rename(temporary, destination);
      {
        std::lock_guard<std::mutex> lock(state_mutex);
        last_save_directory = destination.string();
        last_save_error.clear();
      }
      if (saved_path) {
        *saved_path = destination.string();
      }
      RCLCPP_INFO(node.get_logger(), "Saved optimized backend map: %s",
                  destination.c_str());
      return true;
    } catch (const std::exception &error) {
      setSaveError(error.what());
      RCLCPP_ERROR(node.get_logger(), "Backend save failed: %s", error.what());
      return false;
    }
  }

  // 原子 exchange 防止重复收尾。停定时器，等待管线完成，按配置保存最终地图。
  void shutdown() {
    if (stopped.exchange(true)) {
      return;
    }
    pump_timer.reset();
    output_timer.reset();
    map_timer.reset();
    try {
      pipeline->shutdown();
      if (auto_save_on_shutdown && pipeline->submapCount() > 0) {
        std::string ignored;
        saveBackend(&ignored);
      }
    } catch (const std::exception &error) {
      RCLCPP_ERROR(node.get_logger(), "Backend shutdown failed: %s",
                   error.what());
    }
  }

  void setError(const std::string &error) {
    std::lock_guard<std::mutex> lock(state_mutex);
    last_error = error;
  }

  std::string currentError() const {
    std::lock_guard<std::mutex> lock(state_mutex);
    return last_error;
  }

  void setSaveError(const std::string &error) {
    std::lock_guard<std::mutex> lock(state_mutex);
    last_save_error = error;
  }

  std::string lastSaveError() const {
    std::lock_guard<std::mutex> lock(state_mutex);
    return last_save_error;
  }

  BackendNode &node;
  GlimFrameAdapterConfig adapter;
  std::unique_ptr<KeyframeSelector> keyframe_selector;
  std::unique_ptr<BackendPipeline> pipeline;
  std::unique_ptr<PoseCorrectionSmoother> correction_smoother;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;

  std::string input_topic;
  std::string map_frame;
  std::string world_frame;
  std::string output_root;
  bool publish_tf = true;
  bool require_tracking_phase = true;
  bool auto_save_on_shutdown = true;
  int max_backend_queue = 50;
  double output_period = 0.5;
  double map_period = 2.0;
  double preview_voxel_size = 0.35;
  double save_voxel_size = 0.25;

  rclcpp::CallbackGroup::SharedPtr input_group;
  rclcpp::CallbackGroup::SharedPtr output_group;
  rclcpp::CallbackGroup::SharedPtr save_group;
  rclcpp::Subscription<dima_lio::msg::BackendFrame>::SharedPtr
      frame_subscription;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr optimized_path_publisher;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr frontend_path_publisher;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_publisher;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr
      loop_publisher;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr
      status_publisher;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr
      raw_correction_publisher;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr
      smoothed_correction_publisher;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_service;
  rclcpp::TimerBase::SharedPtr pump_timer;
  rclcpp::TimerBase::SharedPtr output_timer;
  rclcpp::TimerBase::SharedPtr map_timer;

  mutable std::mutex state_mutex;
  std::mutex save_mutex;
  std::vector<TimedPose> frontend_trajectory;
  builtin_interfaces::msg::Time last_input_stamp;
  std::string last_error;
  std::string last_save_error;
  std::string last_save_directory;
  std::chrono::steady_clock::time_point last_correction_update;
  std::size_t last_map_submaps = 0;
  std::uint64_t last_map_loops = 0;

  std::atomic<bool> stopped{false};
  std::atomic<std::uint64_t> input_frames{0};
  std::atomic<std::uint64_t> accepted_keyframes{0};
  std::atomic<std::uint64_t> invalid_frames{0};
  std::atomic<std::uint64_t> phase_rejections{0};
  std::atomic<std::uint64_t> keyframe_rejections{0};
  std::atomic<std::uint64_t> overload_drops{0};
  std::atomic<std::uint64_t> completed_submaps{0};
  std::atomic<std::uint64_t> published_map_points{0};
  std::atomic<std::uint64_t> correction_rejections{0};
};

BackendNode::BackendNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node("dima_lio_glim_backend", options),
      impl_(std::make_unique<Impl>(*this)) {}

BackendNode::~BackendNode() = default;

} // namespace dima_lio_glim_backend
