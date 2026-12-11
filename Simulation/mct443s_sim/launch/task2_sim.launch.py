import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('mct443s_sim')
    urdf_template = os.path.join(pkg_share, 'urdf', 'robot.urdf')
    world_path = os.path.join(pkg_share, 'world', 'task2_world.sdf')
    controller_cfg = os.path.join(pkg_share, 'config', 'joint_controller.yaml')
    ekf_cfg = os.path.join(pkg_share, 'config', 'ekf.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    show_debug = LaunchConfiguration('show_debug')

    # Inject installed controller YAML path dynamically (portable across machines)
    with open(urdf_template, 'r', encoding='utf-8') as f:
        robot_desc = f.read().replace('@CONTROLLER_CONFIG_PATH@', controller_cfg)

    resolved_urdf = os.path.join(tempfile.gettempdir(), 'mct443s_robot_task2.urdf')
    with open(resolved_urdf, 'w', encoding='utf-8') as f:
        f.write(robot_desc)

    gz_resource = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.dirname(pkg_share),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': use_sim_time}],
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_path}'}.items(),
    )

    bridge_gz = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/tof_front_left@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/tof_front_center@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/tof_front_right@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    # Spawn centered in Task 2's RIGHT 50 cm lane at x = 0.0, y = -0.25 facing +X
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-file', resolved_urdf,
            '-name', 'mct443s_amr',
            '-x', '0.0',
            '-y', '-0.25',
            '-z', '0.10',
            '-Y', '-1.5708',
        ],
        output='screen',
    )

    controllers = TimerAction(
        period=6.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
                output='screen',
            ),
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['diff_drive_controller', '--controller-manager', '/controller_manager'],
                output='screen',
            ),
        ],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_cfg, {'use_sim_time': use_sim_time}],
    )

    odom_filter = Node(
        package='mct443s_sim',
        executable='odom_filter_node.py',
        name='odom_filter_node',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    autonomy_nodes = TimerAction(
        period=9.0,
        actions=[
            Node(
                package='mct443s_sim',
                executable='lane_detection_node.py',
                name='lane_detection_node',
                condition=IfCondition(autostart),
                parameters=[{'use_sim_time': use_sim_time, 'show_debug_window': show_debug}],
                output='screen',
            ),
            Node(
                package='mct443s_sim',
                executable='obstacle_detection_node.py',
                name='obstacle_detection_node',
                condition=IfCondition(autostart),
                parameters=[{'use_sim_time': use_sim_time, 'threshold_m': 0.95}],
                output='screen',
            ),
            Node(
                package='mct443s_sim',
                executable='lane_switcher_node.py',
                name='lane_switcher_node',
                condition=IfCondition(autostart),
                parameters=[{'use_sim_time': use_sim_time, 'lane_width_m': 0.56}],
                output='screen',
            ),
            Node(
                package='mct443s_sim',
                executable='motion_controller_node.py',
                name='motion_controller_node',
                condition=IfCondition(autostart),
                parameters=[{'use_sim_time': use_sim_time, 'track_length_m': 11.6}],
                output='screen',
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true', description='Launch perception & control nodes automatically'),
        DeclareLaunchArgument('show_debug', default_value='false', description='Show OpenCV debug windows'),
        gz_resource,
        robot_state_publisher,
        gazebo,
        bridge_gz,
        spawn_robot,
        controllers,
        ekf_node,
        odom_filter,
        autonomy_nodes,
    ])
