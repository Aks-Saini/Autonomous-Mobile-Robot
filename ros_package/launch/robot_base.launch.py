import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('amr_bringup')
    ekf_config = os.path.join(pkg_share, 'config', 'ekf.yaml')
    mux_config = os.path.join(pkg_share, 'config', 'twist_mux.yaml')
    smoother_config = os.path.join(pkg_share, 'config', 'vel_smoother.yaml')

    return LaunchDescription([
        # 1. ESP32 Binary Serial Bridge (460800 baud)
        Node(
            package='amr_bringup',
            executable='amr_serial_bridge',
            name='amr_serial_bridge',
            output='screen',
            parameters=[{
                'serial_port': '/dev/esp32_amr',
                'baud_rate': 460800,
                'wheel_diameter': 0.100,
                'ticks_per_rev': 540,
                'track_width': 0.420,
                'publish_tf': False,  # Handled by EKF below
            }],
        ),

        # 2. Static TF: base_link -> imu_link (on base plane, 4 cm right, flipped 180 deg to match chassis front)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_imu_tf',
            arguments=['--x', '0.0', '--y', '-0.04', '--z', '0.0',
                       '--roll', '0.0', '--pitch', '0.0', '--yaw', '3.14159',
                       '--frame-id', 'base_link', '--child-frame-id', 'imu_link'],
        ),

        # 3. Static TF: base_link -> laser_frame (10 cm forward, 10 cm above base_link)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_laser_tf',
            arguments=['--x', '0.10', '--y', '0.0', '--z', '0.10',
                       '--roll', '0.0', '--pitch', '0.0', '--yaw', '3.14159',
                       '--frame-id', 'base_link', '--child-frame-id', 'laser_frame'],
        ),


        # 4. EKF Sensor Fusion (/odom + /imu/data -> /odometry/filtered & odom->base_link TF)
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config],
	    arguments=['--ros-args', '--log-level', 'rclcpp:=WARN'],
        ),

        # 5. Command Multiplexer (/cmd_vel_teleop + /cmd_vel_nav -> /cmd_vel_muxed)
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            output='screen',
            parameters=[mux_config],
            remappings=[('cmd_vel_out', '/cmd_vel_muxed')],
        ),

        # 6. Velocity Smoother (/cmd_vel_muxed -> /cmd_vel)
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[smoother_config],
            remappings=[
                ('cmd_vel', '/cmd_vel_muxed'),
                ('cmd_vel_smoothed', '/cmd_vel'),
            ],
        ),

        # 7. Lifecycle Manager to automatically activate velocity_smoother
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_base',
            output='screen',
            parameters=[{
                'autostart': True,
                'node_names': ['velocity_smoother'],
            }],
        ),
    ])

