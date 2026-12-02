#pragma once

#include <memory>

#include <rclcpp/rclcpp.hpp>

namespace dima_lio_glim_backend {

class BackendNode : public rclcpp::Node {
public:
  explicit BackendNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  ~BackendNode() override;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace dima_lio_glim_backend
