#ifndef MATCH_DIAGNOSTICS_OUTPUT_H_
#define MATCH_DIAGNOSTICS_OUTPUT_H_

#include <fstream>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "lio/match_diagnostics.h"
#include "dima_lio/msg/match_metrics.hpp"

namespace LI2Sup {

class MatchDiagnosticsOutput {
public:
  MatchDiagnosticsOutput(
      rclcpp::Node& node,
      MatchDiagnosticsConfig config,
      const std::string& log_root,
      double marker_z_offset);

  void publish(const MatchDiagnostics& metrics);

private:
  static builtin_interfaces::msg::Time ToRosTime(double seconds);
  static std::string CurrentWallTimeIso8601();
  static std::string CurrentRunDirectoryName();

  dima_lio::msg::MatchMetrics ToRosMessage(
      const MatchDiagnostics& metrics) const;
  visualization_msgs::msg::Marker ToMarker(
      const MatchDiagnostics& metrics,
      const builtin_interfaces::msg::Time& stamp) const;

  rclcpp::Logger logger_;
  MatchDiagnosticsConfig config_;
  double marker_z_offset_;
  rclcpp::Publisher<dima_lio::msg::MatchMetrics>::SharedPtr metrics_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  std::ofstream csv_;
};

}  // namespace LI2Sup

#endif
