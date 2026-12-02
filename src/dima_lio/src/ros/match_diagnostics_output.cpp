#include "ros/match_diagnostics_output.h"

#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <system_error>

namespace LI2Sup {
namespace {

geometry_msgs::msg::Quaternion QuaternionFromRpy(
    double roll, double pitch, double yaw) {
  const double cr = std::cos(roll * 0.5);
  const double sr = std::sin(roll * 0.5);
  const double cp = std::cos(pitch * 0.5);
  const double sp = std::sin(pitch * 0.5);
  const double cy = std::cos(yaw * 0.5);
  const double sy = std::sin(yaw * 0.5);

  geometry_msgs::msg::Quaternion q;
  q.w = cr * cp * cy + sr * sp * sy;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
  return q;
}

void SetMarkerColor(
    const MatchDiagnostics& metrics,
    const MatchDiagnosticsConfig& config,
    std_msgs::msg::ColorRGBA& color) {
  color.a = 1.0F;

  if (metrics.phase == MatchPhase::WAITING) {
    color.r = 0.75F;
    color.g = 0.75F;
    color.b = 0.75F;
    return;
  }

  if (metrics.phase == MatchPhase::INITIALIZING) {
    color.r = 0.20F;
    color.g = 0.75F;
    color.b = 1.00F;
    return;
  }

  if (metrics.phase == MatchPhase::INIT_FAILED ||
      !std::isfinite(metrics.score) ||
      metrics.score < config.yellow_score) {
    color.r = 1.00F;
    color.g = 0.20F;
    color.b = 0.15F;
    return;
  }

  if (metrics.score < config.green_score) {
    color.r = 1.00F;
    color.g = 0.80F;
    color.b = 0.10F;
    return;
  }

  color.r = 0.20F;
  color.g = 1.00F;
  color.b = 0.25F;
}

}  // namespace

MatchDiagnosticsOutput::MatchDiagnosticsOutput(
    rclcpp::Node& node,
    MatchDiagnosticsConfig config,
    const std::string& log_root,
    double marker_z_offset)
    : logger_(node.get_logger()),
      config_(config),
      marker_z_offset_(marker_z_offset) {
  metrics_pub_ = node.create_publisher<dima_lio::msg::MatchMetrics>(
      "/lio/match_metrics", rclcpp::QoS(20).reliable());
  marker_pub_ = node.create_publisher<visualization_msgs::msg::Marker>(
      "/lio/match_status",
      rclcpp::QoS(1).reliable().transient_local());

  const std::filesystem::path root(log_root);
  std::filesystem::path run_dir = root / CurrentRunDirectoryName();
  std::error_code error;
  std::filesystem::create_directories(run_dir, error);

  if (error) {
    RCLCPP_ERROR(
        logger_, "Cannot create match diagnostics directory '%s': %s",
        run_dir.c_str(), error.message().c_str());
    return;
  }

  std::filesystem::path csv_path = run_dir / "matching.csv";
  int suffix = 1;
  while (std::filesystem::exists(csv_path)) {
    run_dir = root / (CurrentRunDirectoryName() + "_" + std::to_string(suffix++));
    std::filesystem::create_directories(run_dir, error);
    if (error) {
      RCLCPP_ERROR(
          logger_, "Cannot create match diagnostics directory '%s': %s",
          run_dir.c_str(), error.message().c_str());
      return;
    }
    csv_path = run_dir / "matching.csv";
  }

  csv_.open(csv_path, std::ios::out | std::ios::trunc);
  if (!csv_.is_open()) {
    RCLCPP_ERROR(
        logger_, "Cannot open match diagnostics CSV '%s'",
        csv_path.c_str());
    return;
  }

  csv_ << MatchCsvHeader() << '\n';
  csv_.flush();
  RCLCPP_INFO(
      logger_, "Match diagnostics CSV: %s", csv_path.c_str());
}

void MatchDiagnosticsOutput::publish(const MatchDiagnostics& metrics) {
  const auto msg = ToRosMessage(metrics);
  metrics_pub_->publish(msg);
  marker_pub_->publish(ToMarker(metrics, msg.header.stamp));

  if (csv_.is_open()) {
    csv_ << FormatMatchCsvRow(metrics, CurrentWallTimeIso8601()) << '\n';
    csv_.flush();
  }
}

builtin_interfaces::msg::Time MatchDiagnosticsOutput::ToRosTime(double seconds) {
  builtin_interfaces::msg::Time stamp;
  if (!std::isfinite(seconds) || seconds < 0.0) {
    return stamp;
  }

  const auto total_nanoseconds = static_cast<std::int64_t>(
      std::llround(seconds * 1e9));
  std::int64_t whole_seconds = total_nanoseconds / 1000000000LL;
  std::int64_t nanoseconds = total_nanoseconds % 1000000000LL;
  if (nanoseconds < 0) {
    whole_seconds--;
    nanoseconds += 1000000000LL;
  }
  stamp.sec = static_cast<std::int32_t>(whole_seconds);
  stamp.nanosec = static_cast<std::uint32_t>(nanoseconds);
  return stamp;
}

std::string MatchDiagnosticsOutput::CurrentWallTimeIso8601() {
  const auto now = std::chrono::system_clock::now();
  const auto milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>(
      now.time_since_epoch()) % 1000;
  const std::time_t time = std::chrono::system_clock::to_time_t(now);
  std::tm local_time{};
  localtime_r(&time, &local_time);

  std::ostringstream out;
  out << std::put_time(&local_time, "%Y-%m-%dT%H:%M:%S") << '.'
      << std::setfill('0') << std::setw(3) << milliseconds.count()
      << std::put_time(&local_time, "%z");
  return out.str();
}

std::string MatchDiagnosticsOutput::CurrentRunDirectoryName() {
  const std::time_t time = std::time(nullptr);
  std::tm local_time{};
  localtime_r(&time, &local_time);
  std::ostringstream out;
  out << std::put_time(&local_time, "%Y%m%d_%H%M%S");
  return out.str();
}

dima_lio::msg::MatchMetrics MatchDiagnosticsOutput::ToRosMessage(
    const MatchDiagnostics& metrics) const {
  dima_lio::msg::MatchMetrics msg;
  msg.header.stamp = ToRosTime(metrics.source_time);
  msg.header.frame_id = "world";
  msg.phase = static_cast<std::uint8_t>(metrics.phase);
  msg.frame_index = metrics.frame_index;
  msg.raw_points = metrics.raw_points;
  msg.downsampled_points = metrics.downsampled_points;
  msg.candidate_points = metrics.candidate_points;
  msg.inlier_points = metrics.inlier_points;
  msg.inlier_ratio = metrics.inlier_ratio;
  msg.mean_abs_residual = metrics.mean_abs_residual;
  msg.rmse = metrics.rmse;
  msg.score = metrics.score;
  msg.processing_time_ms = metrics.processing_time_ms;
  msg.observation_iterations = metrics.observation_iterations;
  msg.pose.position.x = metrics.x;
  msg.pose.position.y = metrics.y;
  msg.pose.position.z = metrics.z;
  msg.pose.orientation = QuaternionFromRpy(
      metrics.roll, metrics.pitch, metrics.yaw);
  msg.roll = metrics.roll;
  msg.pitch = metrics.pitch;
  msg.yaw = metrics.yaw;
  msg.ndt_converged = metrics.ndt_converged;
  msg.ndt_fitness = metrics.ndt_fitness;
  msg.icp_converged = metrics.icp_converged;
  msg.icp_fitness = metrics.icp_fitness;
  return msg;
}

visualization_msgs::msg::Marker MatchDiagnosticsOutput::ToMarker(
    const MatchDiagnostics& metrics,
    const builtin_interfaces::msg::Time& stamp) const {
  visualization_msgs::msg::Marker marker;
  marker.header.stamp = stamp;
  marker.header.frame_id = "world";
  marker.ns = "match_diagnostics";
  marker.id = 0;
  marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.position.x = metrics.x;
  marker.pose.position.y = metrics.y;
  marker.pose.position.z = metrics.z + marker_z_offset_;
  marker.pose.orientation.w = 1.0;
  marker.scale.z = 3.0;
  SetMarkerColor(metrics, config_, marker.color);
  marker.text = FormatMatchStatusText(metrics);
  return marker;
}

}  // namespace LI2Sup
