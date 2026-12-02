#!/usr/bin/env bash
set -e
# 加载和回放端相同的离线环境。
source /home/dimagy/ws/mapping_tools/mapping_env.sh
# 为每轮建图分配输出目录并保留对应参数，方便查回本轮地图的来源。
mapping_run="/home/dimagy/ws/mapping_runs/optimized_$(TZ=Asia/Shanghai date +%Y%m%d_%H%M%S)"
mkdir -p "$mapping_run"
cp /home/dimagy/ws/mapping_tools/config/*_optimized.yaml "$mapping_run/"
printf '%s\n' "$mapping_run" > /home/dimagy/ws/mapping_runs/latest_optimized_run.txt
printf '本次输出目录：%s\n' "$mapping_run"
printf '等建图节点启动后，在另一个终端运行 play_optimized_bag.sh。\n'
printf '回放结束后等待 10 秒，再在此终端按 Ctrl+C；后端会完成优化并保存地图。\n'
# exec 用 ROS launch 替换当前 shell，便于在终端停止该轮建图。
exec ros2 launch /home/dimagy/ws/mapping_tools/optimized_mapping.launch.py "output_root:=$mapping_run"
