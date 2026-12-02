#!/usr/bin/env bash
set -e
source /home/dimagy/ws/mapping_tools/mapping_env.sh
# 手动回放入口使用这里指定的同步包。一键建图助手会直接传入本轮同步包路径。
mapping_bag=/home/dimagy/ws/mapping_runs/dual_sync_20261124_114517_solo
if [ ! -f "$mapping_bag/metadata.yaml" ]; then
    printf '同步录包尚未准备完成：%s\n' "$mapping_bag" >&2
    exit 1
fi
# 开启仿真时钟。第一个位置参数可指定倍率，省略时使用 1.0 倍速。
exec ros2 bag play "$mapping_bag" --clock 100 --rate "${1:-1.0}" --read-ahead-queue-size 1000 --disable-keyboard-controls
