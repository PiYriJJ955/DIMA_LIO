# 双雷达离线建图脚本

`src/dima_lio/` 是 LIO 前端，`src/dima_lio_glim_backend/` 是 GLIM 后端的 ROS 接入、闭环和地图输出，`src/basic/` 提供公共数学类型。

`prepare_dual_bag.py` 将原始 Livox 录包配对成同步包。`optimized_mapping.launch.py` 启动前后端与轨迹录制，`config/` 包含本流程的参数。`export_dense_optimized.py` 将后端子图修正应用到完整频率的前端轨迹。

这些脚本保留原工作区的运行方式。使用前需要 ROS 2 Humble、Livox 驱动，以及与后端兼容的 GLIM、gtsam_points 和 GTSAM。脚本和配置中的绝对路径以及手动回放脚本中的录包路径需按部署环境调整。完整轨迹导出还需要原工作区中的 `map_editor.cleaning` 及其依赖。原始录包、生成的地图和本机安装目录独立提供。
