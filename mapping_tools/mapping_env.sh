#!/usr/bin/env bash
# Shared isolated ROS environment for offline mapping and bag playback.
source /opt/ros/humble/setup.bash
source /home/dimagy/ws/install/setup.bash
source /home/dimagy/ws/mapping_tools/backend_ws/install/local_setup.bash
export ROS_DOMAIN_ID=87
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OMP_NUM_THREADS=2
export OPENBLAS_NUM_THREADS=2
export LD_LIBRARY_PATH="/usr/lib/x86_64-linux-gnu:/home/dimagy/slam/glim_location/install/glim/lib:/home/dimagy/slam/glim_location/install/gtsam_points/lib:${LD_LIBRARY_PATH:-}"
