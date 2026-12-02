#include "dima_lio_glim_backend/glim_frame_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <Eigen/Geometry>
#include <gtsam_points/features/covariance_estimation.hpp>
#include <gtsam_points/types/point_cloud_cpu.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

namespace dima_lio_glim_backend {

namespace {

void SetError(std::string *error, const std::string &message) {
  if (error) {
    *error = message;
  }
}

bool SameStamp(const builtin_interfaces::msg::Time &lhs,
               const builtin_interfaces::msg::Time &rhs) {
  return lhs.sec == rhs.sec && lhs.nanosec == rhs.nanosec;
}

double ToSeconds(const builtin_interfaces::msg::Time &stamp) {
  return static_cast<double>(stamp.sec) +
         static_cast<double>(stamp.nanosec) * 1e-9;
}

std::optional<Eigen::Isometry3d>
// 将 ROS 的平移、四元数转成 Eigen 刚体变换。检查数值并归一化旋转。
PoseToIsometry(const geometry_msgs::msg::Pose &pose) {
  const Eigen::Vector3d translation(pose.position.x, pose.position.y,
                                    pose.position.z);
  Eigen::Quaterniond rotation(pose.orientation.w, pose.orientation.x,
                              pose.orientation.y, pose.orientation.z);
  if (!translation.allFinite() || !rotation.coeffs().allFinite() ||
      rotation.norm() < 1e-9) {
    return std::nullopt;
  }

  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.translation() = translation;
  transform.linear() = rotation.normalized().toRotationMatrix();
  return transform;
}

} // namespace

std::optional<GlimFrameConversion>
// 检查点云和位姿处于同一消息时刻，并且点云已经表达在参考 IMU 系。
ConvertBackendFrame(const dima_lio::msg::BackendFrame &message,
                    const GlimFrameAdapterConfig &config, std::string *error) {
  if (message.header.frame_id != "imu" ||
      message.cloud.header.frame_id != message.header.frame_id) {
    SetError(error, "backend cloud frame must match the imu message frame");
    return std::nullopt;
  }
  if (!SameStamp(message.header.stamp, message.cloud.header.stamp)) {
    SetError(error, "backend cloud and pose timestamp mismatch");
    return std::nullopt;
  }

  const auto pose = PoseToIsometry(message.pose);
  if (!pose) {
    SetError(error, "backend pose is not finite or has an invalid quaternion");
    return std::nullopt;
  }

  pcl::PointCloud<pcl::PointXYZI> pcl_cloud;
  // 从 ROS 二进制点云提取 XYZI，转换时过滤非有限点，存成齐次坐标和独立强度数组。
  pcl::fromROSMsg(message.cloud, pcl_cloud);

  std::vector<Eigen::Vector4d> points;
  std::vector<double> intensities;
  points.reserve(pcl_cloud.size());
  intensities.reserve(pcl_cloud.size());
  std::size_t rejected_points = 0;
  for (const auto &point : pcl_cloud) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z) || !std::isfinite(point.intensity)) {
      ++rejected_points;
      continue;
    }
    points.emplace_back(point.x, point.y, point.z, 1.0);
    intensities.emplace_back(point.intensity);
  }

  if (points.size() < config.min_points) {
    SetError(error, "too few valid backend cloud points");
    return std::nullopt;
  }

  // 局部协方差由邻域点估计，分别描述各方向上的点分布。
  auto cloud = std::make_shared<gtsam_points::PointCloudCPU>(points);
  cloud->add_intensities(intensities);
  const int neighbors = std::clamp(config.covariance_neighbors, 3,
                                   static_cast<int>(points.size()) - 1);
  cloud->add_covs(gtsam_points::estimate_covariances(
      points, neighbors, std::max(1, config.covariance_threads)));

  auto frame = std::make_shared<glim::EstimationFrame>();
  frame->id = static_cast<long>(message.frame_id);
  frame->stamp = ToSeconds(message.header.stamp);
  // 输入点已经在 IMU 系，所以 GLIM 帧内使用单位雷达外参，避免重复变换。
  frame->T_lidar_imu = Eigen::Isometry3d::Identity();
  frame->frame_id = glim::FrameID::IMU;
  frame->set_T_world_sensor(glim::FrameID::IMU, *pose);
  frame->v_world_imu = Eigen::Vector3d(message.velocity.x, message.velocity.y,
                                       message.velocity.z);
  frame->imu_bias.setZero();
  frame->frame = cloud;

  if (!frame->v_world_imu.allFinite()) {
    SetError(error, "backend velocity is not finite");
    return std::nullopt;
  }

  if (error) {
    error->clear();
  }
  return GlimFrameConversion{frame, rejected_points};
}

} // namespace dima_lio_glim_backend
