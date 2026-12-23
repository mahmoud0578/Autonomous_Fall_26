"""
MCT443s Unified Robot Launch File (Task 1 & Task 2).

Arguments:
  task             : '1' (lane following only) or '2' (lane following + obstacle avoidance)
  auto_start       : 'false' (wait for /gui_command 'auto') or 'true' (start immediately)
  use_ekf          : 'true' (2D EKF ekf_node, default) or 'false' (mecanum_odometry_node)
  use_ir_sensors   : 'true' (VL53L0X + 4x IR proximity) or 'false' (VL53L0X only)
  enable_auto_stop : 'false' (continuous) or 'true' (stop automatically at 10.0 m)
  camera_source    : 'auto' (native rpicam-vid or Docker TCP bridge) or 'v4l2'
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    task = LaunchConfiguration('task')
    auto_start = LaunchConfiguration('auto_start')
    use_ekf = LaunchConfiguration('use_ekf')
    use_ir_sensors = LaunchConfiguration('use_ir_sensors')
    enable_auto_stop = LaunchConfiguration('enable_auto_stop')
    track_length_m = LaunchConfiguration('track_length_m')
    camera_source = LaunchConfiguration('camera_source')
    use_serial_bridge = LaunchConfiguration('use_serial_bridge')

    is_task2 = IfCondition(PythonExpression(["'", task, "' == '2'"]))

    base_nodes = [
        Node(
            package='mecanum_controller_pkg',
            executable='esp_serial_bridge',
            condition=IfCondition(use_serial_bridge),
            output='screen',
        ),
        Node(
            package='imu_pkg',
            executable='imu_node',
            output='screen',
        ),
        Node(
            package='mecanum_controller_pkg',
            executable='mecanum_controller_node',
            output='screen',
        ),
        Node(
            package='mecanum_controller_pkg',
            executable='mecanum_odometry_node',
            condition=UnlessCondition(use_ekf),
            output='screen',
        ),
        Node(
            package='imu_pkg',
            executable='ekf_node',
            condition=IfCondition(use_ekf),
            output='screen',
        ),
        Node(
            package='navigation_pkg',
            executable='line_follower',
            parameters=[{
                'auto_start': auto_start,
                'enable_avoidance': PythonExpression(["'", task, "' == '2'"]),
                'enable_auto_stop': enable_auto_stop,
                'track_length_m': track_length_m,
            }],
            output='screen',
        ),
        # Obstacle detection (always active so GUI distance health works in both Task 1 & 2)
        Node(
            package='my_auto_sensors',
            executable='obstacle_detect.py',
            parameters=[{
                'threshold_mm': 130,
                'debounce_hits': 1,
                'min_sensors_hit': 2,
                'xshut_pins': [27, 22, 23],
                'tof_addresses': [0x30, 0x31, 0x32],
                'tof_names': ['left', 'center', 'right'],
                'use_ir_sensors': use_ir_sensors,
                'ir_active_low': True,
            }],
            output='screen',
        ),
        Node(
            package='imu_pkg',
            executable='position_pid_node',
            condition=is_task2,
            output='screen',
        ),
        Node(
            package='navigation_pkg',
            executable='obstacle_avoid_node',
            condition=is_task2,
            parameters=[{
                'auto_start': auto_start,
                'lane_shift_dist': 0.40,
                'turn_angle_deg': 45.0,
                'stop_pause_sec': 0.30,
                'backup_dist': 0.20,
                'backup_speed': 0.045,
                'pass_dist': 0.0,
                'cooldown_sec': 2.2,
            }],
            output='screen',
        ),
    ]

    camera_nodes = TimerAction(
        period=2.0,
        actions=[
            Node(
                package='camera_pkg',
                executable='camera_publisher',
                parameters=[{'source': camera_source}],
                output='screen',
            ),
            Node(
                package='camera_pkg',
                executable='lane_detection_node',
                parameters=[{'save_debug': False}],
                output='screen',
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='2'),
        DeclareLaunchArgument('auto_start', default_value='false'),
        DeclareLaunchArgument('use_ekf', default_value='true'),
        DeclareLaunchArgument('use_ir_sensors', default_value='false'),
        DeclareLaunchArgument('enable_auto_stop', default_value='true'),
        DeclareLaunchArgument('track_length_m', default_value='10.0'),
        DeclareLaunchArgument('camera_source', default_value='auto'),
        DeclareLaunchArgument('use_serial_bridge', default_value='true'),
        *base_nodes,
        camera_nodes,
    ])
