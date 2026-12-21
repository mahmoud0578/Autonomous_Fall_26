"""MCT443s Task 2 Launch File: Two-Lane Obstacle Avoidance with Lane Switching."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('auto_start', default_value='false'),
        DeclareLaunchArgument('use_ekf', default_value='false'),
        DeclareLaunchArgument('use_ir_sensors', default_value='true'),
        DeclareLaunchArgument('enable_auto_stop', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('navigation_pkg'), 'launch', 'full_robot.launch.py'
                ])
            ]),
            launch_arguments={
                'task': '2',
                'auto_start': LaunchConfiguration('auto_start'),
                'use_ekf': LaunchConfiguration('use_ekf'),
                'use_ir_sensors': LaunchConfiguration('use_ir_sensors'),
                'enable_auto_stop': LaunchConfiguration('enable_auto_stop'),
            }.items(),
        ),
    ])
