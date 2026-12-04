import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dir = get_package_share_directory('simple_go2_slam')
    param_file = os.path.join(pkg_dir, 'config', 'laserscan_params.yaml')
    ekf_param_file = os.path.join(pkg_dir, 'config', 'ekf.yaml')
    rviz_config_file = os.path.join(pkg_dir, 'rviz', 'slam.rviz')
    # Clocks are synced with chrony (PC) + timesyncd (robot), so no offset.
    # Set a manual value here only if the sync is not running.
    time_offset_seconds = 0.0
    use_ekf = LaunchConfiguration('use_ekf')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_ekf',
            default_value='false',
            description='true: robot_localization EKF publishes '
                        'odom -> base_link; false: taken directly from '
                        '/utlidar/robot_odom',
        ),

        # 1. Cloud relay: Unitree odom-frame cloud -> base_link
        Node(
            package='simple_go2_slam',
            executable='cloud_relay',
            name='cloud_relay',
            parameters=[{'time_offset_seconds': time_offset_seconds}]
        ),

        # 2. Odometry relay (/odom_local, used by Nav2 and the EKF)
        Node(
            package='simple_go2_slam',
            executable='odom_relay',
            name='odom_relay',
            parameters=[{'time_offset_seconds': time_offset_seconds}]
        ),

        # 3a. Default: odom -> base_link straight from Unitree odometry
        Node(
            package='simple_go2_slam',
            executable='odom_to_tf',
            name='odom_to_tf',
            parameters=[{'time_offset_seconds': time_offset_seconds}],
            condition=UnlessCondition(use_ekf)
        ),

        # 3b. use_ekf:=true: IMU relay + EKF publish odom -> base_link
        Node(
            package='simple_go2_slam',
            executable='imu_relay',
            name='imu_relay',
            parameters=[{'time_offset_seconds': time_offset_seconds}],
            condition=IfCondition(use_ekf)
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            parameters=[ekf_param_file],
            condition=IfCondition(use_ekf)
        ),

        # 5. Robot marker for RViz
        Node(
            package='simple_go2_slam',
            executable='robot_marker',
            name='robot_marker'
        ),

        # 6. Disabled temporarily to test camera visualization without
        # publishing base_link -> camera_link.
        # Node(
        #     package='tf2_ros',
        #     executable='static_transform_publisher',
        #     name='camera_link_tf',
        #     arguments=[
        #         '0', '0', '0', '0', '0', '0',
        #         'base_link', 'camera_link'
        #     ]
        #     ),

        # 7. Pointcloud to LaserScan
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            remappings=[
                ('cloud_in', '/cloud_local'),
                ('scan', '/scan')
            ],
            parameters=[param_file]
        ),

        # 8. SLAM Toolbox
        Node(
            package='slam_toolbox',
            executable='sync_slam_toolbox_node',
            name='slam_toolbox',
            parameters=[{
                'odom_frame': 'odom',
                'map_frame': 'map',
                'base_frame': 'base_link',
                'scan_topic': '/scan',
                'mode': 'mapping',
                'use_sim_time': False,
                'qos_overrides./scan.subscription.reliability': 'best_effort',
                'transform_publish_period': 0.05,
                'map_update_interval': 1.0,
                'scan_queue_size': 20,
                'throttle_scans': 1,
                # Was 0.10/0.10: fewer, better-separated scans drift less.
                'minimum_travel_distance': 0.20,
                'minimum_travel_heading': 0.20,
                'minimum_time_interval': 0.10,
                'min_laser_range': 0.45,
                'max_laser_range': 6.0, # si cambio esto ahora mismo, no funciona bien!! no se por que
                'do_loop_closing': True,
                'loop_search_maximum_distance': 10.0,
                'loop_match_minimum_response_coarse': 0.25,
                'loop_match_minimum_response_fine': 0.35,
                'transform_timeout': 0.3,
                'tf_buffer_duration': 30.0,
                'distance_variance_penalty': 0.5,
                'angle_variance_penalty': 1.0,
                'resolution': 0.05
            }]
        ),

        # 9. RViz2 con la configuración precargada
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_file]
        )
    ])