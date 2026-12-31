import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('amr_bringup')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    urdf_file = os.path.join(pkg_share, 'urdf', 'amr.urdf')
    default_world = os.path.join(pkg_share, 'worlds', 'maze.sdf')
    ekf_config = os.path.join(pkg_share, 'config', 'ekf.yaml')
    mux_config = os.path.join(pkg_share, 'config', 'twist_mux.yaml')
    smoother_config = os.path.join(pkg_share, 'config', 'vel_smoother.yaml')

    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    launch_gz = LaunchConfiguration('launch_gz')
    world = LaunchConfiguration('world')
    spawn_x = LaunchConfiguration('x')
    spawn_y = LaunchConfiguration('y')
    spawn_z = LaunchConfiguration('z')
    spawn_yaw = LaunchConfiguration('yaw')

    return LaunchDescription([
        DeclareLaunchArgument('launch_gz', default_value='true',
                              description='Set false if Gazebo is already running'),
        DeclareLaunchArgument('world', default_value=default_world,
                              description='Path to evaluator SDF world file'),
        DeclareLaunchArgument('x', default_value='-2.0', description='Spawn X (m)'),
        DeclareLaunchArgument('y', default_value='-2.0', description='Spawn Y (m)'),
        DeclareLaunchArgument('z', default_value='0.05', description='Spawn Z (m)'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Spawn Yaw (rad)'),

        # 1. Start Gazebo Harmonic (skipped if launch_gz:=false)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')
            ),
            condition=IfCondition(launch_gz),
            launch_arguments={'gz_args': ['-r ', world]}.items(),
        ),

        # 2. Publish URDF & Static Sensor/Wheel Transforms
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_desc,
                'use_sim_time': True,
            }],
        ),

        # 3. Spawn URDF Robot into Active Gazebo World
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-name', 'amr',
                '-topic', 'robot_description',
                '-x', spawn_x,
                '-y', spawn_y,
                '-z', spawn_z,
                '-Y', spawn_yaw,
            ],
            output='screen',
        ),

        # 4. ROS 2 <-> Gazebo Topic Bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
            ],
            output='screen',
        ),

        # 5. EKF Sensor Fusion (/odom + /imu/data -> /odometry/filtered & odom->base_link TF)
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config, {'use_sim_time': True}],
        ),

        # 6. Command Multiplexer (/cmd_vel_teleop + /cmd_vel_nav -> /cmd_vel_muxed)
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            output='screen',
            parameters=[mux_config, {'use_sim_time': True}],
            remappings=[('cmd_vel_out', '/cmd_vel_muxed')],
        ),

        # 7. Velocity Smoother (/cmd_vel_muxed -> /cmd_vel)
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[smoother_config, {'use_sim_time': True}],
            remappings=[
                ('cmd_vel', '/cmd_vel_muxed'),
                ('cmd_vel_smoothed', '/cmd_vel'),
            ],
        ),

        # 8. Lifecycle Manager for velocity_smoother
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_base',
            output='screen',
            parameters=[{
                'autostart': True,
                'use_sim_time': True,
                'node_names': ['velocity_smoother'],
            }],
        ),
    ])
