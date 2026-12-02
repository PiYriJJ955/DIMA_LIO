#pragma once

#include <memory>
#include <optional>
#include <string>

#include <glim/odometry/estimation_frame.hpp>

#include "dima_lio/msg/backend_frame.hpp"

namespace dima_lio_glim_backend {

struct GlimFrameAdapterConfig {
  std::size_t min_points = 10;
  int covariance_neighbors = 10;
  int covariance_threads = 2;
};

struct GlimFrameConversion {
  glim::EstimationFrame::Ptr frame;
  std::size_t rejected_points = 0;
};

std::optional<GlimFrameConversion>
ConvertBackendFrame(const dima_lio::msg::BackendFrame &message,
                    const GlimFrameAdapterConfig &config,
                    std::string *error = nullptr);

} // namespace dima_lio_glim_backend
