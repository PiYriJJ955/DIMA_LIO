# header 时间戳与去畸变点云一致，header.frame_id 是参考 IMU 坐标系。
std_msgs/Header header
# 前端为发往后端的帧分配的递增序号。
uint64 frame_id
# 参考 IMU 到前端 world 的位姿。
geometry_msgs/Pose pose
# 世界坐标系表达的 IMU 速度。
geometry_msgs/Vector3 velocity
# 已去畸变的参考 IMU 系点云。
sensor_msgs/PointCloud2 cloud
# 前端匹配质量和跟踪阶段，用于后端筛选。
float32 match_score
uint8 tracking_phase
