from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os
from launch.actions import SetEnvironmentVariable
from ros_gz_interfaces.srv import SetEntityPose

def generate_launch_description():
    pkg_share = get_package_share_directory('task2')
    model_path = os.path.join(pkg_share, 'urdf', 'robot.urdf')
    world_path = os.path.join(pkg_share, 'world', 'world.sdf')

    use_sim_time = LaunchConfiguration('use_sim_time')

    with open(model_path, 'r') as f:
        robot_desc = f.read()

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': use_sim_time
        }]
    )
    SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.dirname(pkg_share)
    ),

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={'gz_args': f'-r {world_path}'}.items()
    )

    bridge_gz = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/diff_drive_controller/cmd_vel@geometry_msgs/msg/TwistStamped]gz.msgs.Twist', 
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/ir_right@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/ir_left@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/tof_front_left@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/tof_front_center@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/tof_front_right@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/world/default/set_pose@ros_gz_interfaces/srv/SetEntityPose'
        ],
        remappings=[
            ('/world/empty/model/mobile_robot/joint_state', 'joint_states'),
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    odom_filter = Node(
        package='task2',
        executable='odom_filter.py',
        name='odom_filter',
        output='screen'
    )


    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-file', model_path,
            '-name', 'mobile_robot',
            '-x', '-7.0',
            '-y', '-0.25',
            '-z', '0.1',
            '-Y', '-1.57'
        ],
        output='screen'
    )

    joint_state_broadcaster_spawner = TimerAction(
        period=30.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'joint_state_broadcaster',
                    '--controller-manager',
                    '/controller_manager'
                ],
                output='screen',
            )
        ]
    )

    diff_drive_controller_spawner = TimerAction(
        period=30.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'diff_drive_controller',
                    '--controller-manager',
                    '/controller_manager'
                ],
                output='screen',
            )
        ]
    )
        

    ekf_config = os.path.join(pkg_share, 'config', 'ekf.yaml')

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config, {'use_sim_time': use_sim_time}]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation time'
        ),

        SetEnvironmentVariable(
            name='GZ_SIM_RESOURCE_PATH',
            value=os.path.dirname(pkg_share)
        ),

        robot_state_publisher_node,
        gazebo,
        bridge_gz,
        spawn_robot,
        joint_state_broadcaster_spawner,
        diff_drive_controller_spawner,
        ekf_node,
        odom_filter,
    ])