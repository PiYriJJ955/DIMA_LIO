#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "dima_lio_glim_backend/backend_node.hpp"

// 启动独立的后端 ROS 节点，回放时从前端接收选送的点云与位姿。
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<dima_lio_glim_backend::BackendNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),
                                                    3);
  executor.add_node(node);
  executor.spin();
  executor.remove_node(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
