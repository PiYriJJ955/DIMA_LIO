import os
import launch.logging
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dima_lio = get_package_share_directory('dima_lio')
    config_yaml = os.path.join(pkg_dima_lio, 'config', 'livox_360.yaml')
    rviz_config_file = os.path.join(pkg_dima_lio, 'rviz', 'relocation.rviz')

    declare_rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Whether to start RVIZ2'
    )
    rviz_flag = LaunchConfiguration('rviz')

    dima_lio_node = Node(
        package='dima_lio',
        executable='relocation_node',
        name='relocation_node',
        output='screen',
        parameters=[
            config_yaml,
            {
                'lio.map.save_map': False,
                'lio.relocation.update_map': False,
                'lio.diagnostics.enable': True,
                'lio.diagnostics.log_dir': '../../log/matching',
            },
        ],
        arguments=['--ros-args', '--log-level', 'info']
    )

    rviz2_node = Node(
        package='rviz2',
        executable='rviz2',
        name='dima_lio',
        arguments=['-d', rviz_config_file, '--ros-args', '--log-level', 'warn'],
        condition=IfCondition(rviz_flag)
    )

    ld = LaunchDescription()
    ld.add_action(declare_rviz_arg)
    ld.add_action(dima_lio_node)
    ld.add_action(rviz2_node)

    return ld
