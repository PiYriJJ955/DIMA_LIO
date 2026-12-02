#ifndef MATCH_DIAGNOSTICS_H_
#define MATCH_DIAGNOSTICS_H_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>

namespace LI2Sup {

enum class MatchPhase : std::uint8_t {
  WAITING = 0,
  INITIALIZING = 1,
  TRACKING = 2,
  DEGRADED = 3,
  INIT_FAILED = 4,
};

struct MatchDiagnosticsConfig {
  double target_inlier_ratio = 0.50;
  double residual_scale = 0.20;
  double green_score = 70.0;
  double yellow_score = 40.0;
};

struct MatchDiagnostics {
  double source_time = 0.0;
  std::uint64_t frame_index = 0;
  MatchPhase phase = MatchPhase::WAITING;

  std::uint32_t raw_points = 0;
  std::uint32_t downsampled_points = 0;
  std::uint32_t candidate_points = 0;
  std::uint32_t inlier_points = 0;

  double inlier_ratio = 0.0;
  double mean_abs_residual = std::numeric_limits<double>::quiet_NaN();
  double rmse = std::numeric_limits<double>::quiet_NaN();
  double score = std::numeric_limits<double>::quiet_NaN();
  double processing_time_ms = 0.0;
  std::uint32_t observation_iterations = 0;

  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;

  bool ndt_converged = false;
  double ndt_fitness = std::numeric_limits<double>::quiet_NaN();
  bool icp_converged = false;
  double icp_fitness = std::numeric_limits<double>::quiet_NaN();
};

inline double CalculateMatchScore(
    double inlier_ratio, double rmse, const MatchDiagnosticsConfig& config) {
  if (!std::isfinite(inlier_ratio) || !std::isfinite(rmse) ||
      inlier_ratio <= 0.0 || rmse < 0.0 ||
      config.target_inlier_ratio <= 0.0 || config.residual_scale <= 0.0) {
    return 0.0;
  }

  const double coverage = std::clamp(
      inlier_ratio / config.target_inlier_ratio, 0.0, 1.0);
  const double normalized_residual = rmse / config.residual_scale;
  const double residual_quality =
      std::exp(-0.5 * normalized_residual * normalized_residual);
  return std::clamp(
      100.0 * std::sqrt(coverage * residual_quality), 0.0, 100.0);
}

inline MatchPhase ClassifyMatchPhase(
    double score, const MatchDiagnosticsConfig& config) {
  if (!std::isfinite(score) || score < config.yellow_score) {
    return MatchPhase::DEGRADED;
  }
  return MatchPhase::TRACKING;
}

inline const char* MatchPhaseName(MatchPhase phase) {
  switch (phase) {
    case MatchPhase::WAITING:
      return "WAITING";
    case MatchPhase::INITIALIZING:
      return "INITIALIZING";
    case MatchPhase::TRACKING:
      return "TRACKING";
    case MatchPhase::DEGRADED:
      return "DEGRADED";
    case MatchPhase::INIT_FAILED:
      return "INIT_FAILED";
  }
  return "UNKNOWN";
}

inline void FinalizeResidualMetrics(
    std::uint32_t downsampled_points,
    std::uint32_t inlier_points,
    double absolute_residual_sum,
    double squared_residual_sum,
    const MatchDiagnosticsConfig& config,
    MatchDiagnostics& metrics) {
  metrics.downsampled_points = downsampled_points;
  metrics.inlier_points = inlier_points;
  metrics.inlier_ratio = downsampled_points == 0
      ? 0.0
      : static_cast<double>(inlier_points) /
            static_cast<double>(downsampled_points);

  if (inlier_points == 0) {
    metrics.mean_abs_residual = std::numeric_limits<double>::quiet_NaN();
    metrics.rmse = std::numeric_limits<double>::quiet_NaN();
    metrics.score = 0.0;
    metrics.phase = MatchPhase::DEGRADED;
    return;
  }

  metrics.mean_abs_residual =
      absolute_residual_sum / static_cast<double>(inlier_points);
  metrics.rmse = std::sqrt(
      squared_residual_sum / static_cast<double>(inlier_points));
  metrics.score = CalculateMatchScore(metrics.inlier_ratio, metrics.rmse, config);
  metrics.phase = ClassifyMatchPhase(metrics.score, config);
}

inline std::string MatchCsvHeader() {
  return "wall_time,source_time,frame_index,phase,raw_points,"
         "downsampled_points,candidate_points,inlier_points,inlier_ratio,"
         "mean_abs_residual_m,rmse_m,score,processing_time_ms,"
         "observation_iterations,x_m,y_m,z_m,roll_rad,pitch_rad,yaw_rad,"
         "ndt_converged,ndt_fitness,icp_converged,icp_fitness";
}

inline std::string FormatMatchCsvRow(
    const MatchDiagnostics& metrics, const std::string& wall_time) {
  std::ostringstream out;
  out << wall_time << ',' << std::fixed << std::setprecision(9)
      << metrics.source_time << ',' << metrics.frame_index << ','
      << MatchPhaseName(metrics.phase) << ',' << metrics.raw_points << ','
      << metrics.downsampled_points << ',' << metrics.candidate_points << ','
      << metrics.inlier_points << ',' << std::setprecision(6)
      << metrics.inlier_ratio << ',' << metrics.mean_abs_residual << ','
      << metrics.rmse << ',' << metrics.score << ','
      << metrics.processing_time_ms << ',' << metrics.observation_iterations
      << ',' << metrics.x << ',' << metrics.y << ',' << metrics.z << ','
      << metrics.roll << ',' << metrics.pitch << ',' << metrics.yaw << ','
      << static_cast<int>(metrics.ndt_converged) << ',' << metrics.ndt_fitness
      << ',' << static_cast<int>(metrics.icp_converged) << ','
      << metrics.icp_fitness;
  return out.str();
}

inline std::string FormatMatchStatusText(const MatchDiagnostics& metrics) {
  std::ostringstream out;
  out << MatchPhaseName(metrics.phase) << "  #" << metrics.frame_index;

  if (std::isfinite(metrics.score)) {
    out << "  score " << std::fixed << std::setprecision(1) << metrics.score;
  } else {
    out << "  score --";
  }

  out << "\nraw " << metrics.raw_points << "  downsampled "
      << metrics.downsampled_points;
  out << "\ncandidates " << metrics.candidate_points << "  inliers "
      << metrics.inlier_points << " (" << std::fixed << std::setprecision(1)
      << metrics.inlier_ratio * 100.0 << "%)  RMSE ";

  if (std::isfinite(metrics.rmse)) {
    out << std::setprecision(3) << metrics.rmse << " m";
  } else {
    out << "--";
  }

  out << "  MAE ";
  if (std::isfinite(metrics.mean_abs_residual)) {
    out << std::setprecision(3) << metrics.mean_abs_residual << " m";
  } else {
    out << "--";
  }

  out << "\nframe " << std::setprecision(1) << metrics.processing_time_ms
      << " ms  iterations " << metrics.observation_iterations;
  out << "\ntime " << std::setprecision(3) << metrics.source_time;
  out << "\nXYZ " << std::setprecision(2) << metrics.x << ' ' << metrics.y
      << ' ' << metrics.z << "  RPY(rad) " << metrics.roll << ' '
      << metrics.pitch << ' ' << metrics.yaw;

  if (metrics.phase == MatchPhase::INITIALIZING ||
      metrics.phase == MatchPhase::INIT_FAILED) {
    out << "\nNDT ";
    if (std::isfinite(metrics.ndt_fitness)) {
      out << (metrics.ndt_converged ? "OK " : "FAIL ")
          << std::setprecision(3) << metrics.ndt_fitness;
    } else {
      out << "--";
    }
    out << "  ICP ";
    if (std::isfinite(metrics.icp_fitness)) {
      out << (metrics.icp_converged ? "OK " : "FAIL ")
          << std::setprecision(3) << metrics.icp_fitness;
    } else {
      out << "--";
    }
  }

  return out.str();
}

}  // namespace LI2Sup

#endif
