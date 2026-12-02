std_msgs/Header header

uint8 WAITING=0
uint8 INITIALIZING=1
uint8 TRACKING=2
uint8 DEGRADED=3
uint8 INIT_FAILED=4

uint8 phase
uint64 frame_index

uint32 raw_points
uint32 downsampled_points
uint32 candidate_points
uint32 inlier_points

float64 inlier_ratio
float64 mean_abs_residual
float64 rmse
float64 score
float64 processing_time_ms
uint32 observation_iterations

geometry_msgs/Pose pose
float64 roll
float64 pitch
float64 yaw

bool ndt_converged
float64 ndt_fitness
bool icp_converged
float64 icp_fitness
