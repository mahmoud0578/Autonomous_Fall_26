import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('mct443s_sim')
    urdf_path = os.path.join(pkg_share, 'urdf', 'robot.urdf')
    rviz_cfg = os.path.join(pkg_share, 'rviz', 'config.rviz')
    controller_cfg = os.path.join(pkg_share, 'config', 'joint_controller.yaml')

    with open(urdf_path, 'r', encoding='utf-8') as f:
        robot_desc = f.read().replace('@CONTROLLER_CONFIG_PATH@', controller_cfg)

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_desc}],
            output='screen',
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_cfg],
            output='screen',
        ),
    ])
