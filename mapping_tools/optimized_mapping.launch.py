"""Dual MID360 LIO + verified GLIM loops + full-rate trajectory recorder."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


# 一次启动 LIO、闭环后端和轨迹录制，统一使用回放的 /clock。
def generate_launch_description():
    config = Path(__file__).resolve().parent/'config'
    root = LaunchConfiguration('output_root')
    return LaunchDescription([
        DeclareLaunchArgument('output_root'),
        # 给后端留出关闭时消化队列、完成优化和保存地图的时间。
        Node(package='dima_lio_glim_backend', executable='dima_lio_glim_backend_node',
             name='dima_lio_glim_backend', output='screen',
             sigterm_timeout='180', sigkill_timeout='30',
             parameters=[str(config/'backend_dual_optimized.yaml'),
                         {'use_sim_time': True,
                          'save.output_root': PathJoinSubstitution([root, 'maps'])}]),
        # 前端配置指定输入话题、外参、滤波参数和后端发帧间隔。
        Node(package='dima_lio', executable='dima_lio_node', name='dima_lio_node',
             output='screen', parameters=[str(config/'frontend_dual_optimized.yaml'),
                         {'use_sim_time': True,
                          'lio.diagnostics.log_dir': PathJoinSubstitution([root, 'diagnostics'])}]),
        # 旁路保存完整频率前端轨迹和后端诊断供导出与排查。
        ExecuteProcess(cmd=['ros2', 'bag', 'record', '--use-sim-time', '-o',
                            PathJoinSubstitution([root, 'trajectory']),
                            '/lio/odom', '/tf', '/clock', '/lio/match_metrics',
                            '/lio/backend/status', '/lio/backend/map_to_world_raw'],
                       output='log', sigterm_timeout='60', sigkill_timeout='15'),
    ])
