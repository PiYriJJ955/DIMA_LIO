import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    backend_share = get_package_share_directory("dima_lio_glim_backend")
    frontend_share = get_package_share_directory("dima_lio")

    backend_config = os.path.join(backend_share, "config", "backend.yaml")
    frontend_config = os.path.join(frontend_share, "config", "livox_360.yaml")
    rviz_config = os.path.join(backend_share, "rviz", "backend.rviz")

    start_frontend = LaunchConfiguration("start_frontend")
    start_rviz = LaunchConfiguration("rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    output_root = LaunchConfiguration("output_root")

    return LaunchDescription([
        DeclareLaunchArgument("start_frontend", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument(
            "output_root",
            default_value="/home/dimagy/ws/src/DIMA-LIO/backend_maps",
        ),
        SetEnvironmentVariable(
            "LD_LIBRARY_PATH",
            [
                "/usr/lib/x86_64-linux-gnu:",
                EnvironmentVariable("LD_LIBRARY_PATH", default_value=""),
            ],
        ),
        Node(
            package="dima_lio",
            executable="dima_lio_node",
            name="dima_lio_node",
            output="screen",
            condition=IfCondition(start_frontend),
            parameters=[
                frontend_config,
                {
                    "lio.backend.enable": True,
                    "lio.map.save_map": False,
                    "use_sim_time": use_sim_time,
                },
            ],
        ),
        Node(
            package="dima_lio_glim_backend",
            executable="dima_lio_glim_backend_node",
            name="dima_lio_glim_backend",
            output="screen",
            parameters=[
                backend_config,
                {
                    "save.output_root": output_root,
                    "use_sim_time": use_sim_time,
                },
            ],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="dima_lio_glim_backend_rviz",
            output="screen",
            arguments=["-d", rviz_config, "--ros-args", "--log-level", "warn"],
            parameters=[{"use_sim_time": use_sim_time}],
            condition=IfCondition(start_rviz),
        ),
    ])
