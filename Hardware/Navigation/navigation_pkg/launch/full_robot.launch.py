from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, TimerAction


def generate_launch_description():

    reset_old_nodes = ExecuteProcess(
        cmd=[
            'bash', '-c',
            'pkill -f imu_node || true; '
            'pkill -f position_pid_node || true; '
            'pkill -f mecanum_controller_node || true; '
            'pkill -f mecanum_odometry_node || true; '
            'pkill -f obstacle_detect || true; '
            'pkill -f obstacle_avoid_node || true; '
            'pkill -f line_follower || true; '
            'pkill -f lane_detection_node || true; '
            'pkill -f camera_publisher || true; '
            'sleep 1'
        ],
        output='screen'
    )

    # Launch the base robot + sensor nodes first
    start_base_nodes = TimerAction(
        period=1.5,
        actions=[
            Node(
                package='imu_pkg',
                executable='imu_node',
                output='screen'
            ),
            Node(
                package='imu_pkg',
                executable='position_pid_node',
                output='screen'
            ),
            Node(
                package='mecanum_controller_pkg',
                executable='mecanum_controller_node',
                output='screen'
            ),
            Node(
                package='mecanum_controller_pkg',
                executable='mecanum_odometry_node',
                output='screen'
            ),
            Node(
                package='my_auto_sensors',
                # Verify exact installed name in my_auto_sensors/CMakeLists.txt
                # (often 'obstacle_detect.py' for ament_cmake packages)
                executable='obstacle_detect.py',
                parameters=[{
                    'threshold_mm': 450,
                    'debounce_hits': 2,
                    'use_ir_sensors': True,
                    'ir_active_low': True,
                }],
                output='screen'
            ),
            Node(
                package='navigation_pkg',
                executable='obstacle_avoid_node',
                output='screen'
            ),
            Node(
                package='navigation_pkg',
                executable='line_follower',
                output='screen'
            ),
        ]
    )

    # Launch the camera nodes last (2.5 seconds after base nodes)
    start_camera_nodes = TimerAction(
        period=4.0,
        actions=[
            Node(
                package='camera_pkg',
                executable='lane_detection_node',
                parameters=[{
                    'save_debug': False,
                }],
                output='screen'
            ),
            Node(
                package='robot_gui',
                executable='camera_publisher',
                output='screen'
            ),
        ]
    )

    return LaunchDescription([
        reset_old_nodes,
        start_base_nodes,
        start_camera_nodes
    ])