"""ros2 launch amr_gui gui.launch.py [fake:=true] [config:=/path/gui.yaml]"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default = os.path.join(get_package_share_directory('amr_gui'), 'config', 'gui.yaml')
    config = LaunchConfiguration('config')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default),
        DeclareLaunchArgument('fake', default_value='false',
                              description='Also start a fake robot, to test without hardware'),
        Node(package='amr_gui', executable='gui', output='screen',
             arguments=['--config', config]),
        Node(package='amr_gui', executable='fake_robot', output='screen',
             arguments=['--config', config],
             condition=IfCondition(LaunchConfiguration('fake'))),
    ])
