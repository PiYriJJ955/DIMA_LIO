

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "ros/ROSWrapper.h"
#include "lio/dima_lio_reloc.h"


using namespace LI2Sup;

// 建图前端节点入口。创建 ROS 封装层和 LIO，并把输入输出接口交给 LIO。
int main(int argc, char** argv){
  rclcpp::init(argc, argv);

  ROSWrapper::Ptr data_wrapper = std::make_shared<ROSWrapper>();
  
  auto lio = std::make_shared<DimaLIO>();
  lio->setROSWrapper(data_wrapper);
  lio->init();

  // 每 2 ms 调用 process() 尝试取同步数据。定时器和数据回调在同一个互斥回调组。
  auto timer = data_wrapper->create_wall_timer(
    std::chrono::milliseconds(2),
    [lio]() { lio->process(); },
    data_wrapper->getSensorCallbackGroup()
  );

  // 进入 ROS 事件循环。退出后按配置保存前端地图和计时统计。
  rclcpp::spin(data_wrapper);

  lio->saveMap();
  lio->printTimeRecord();

  rclcpp::shutdown();
  return 0;
}
