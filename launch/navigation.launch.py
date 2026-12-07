import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    package_dir = get_package_share_directory('simple_go2_slam')
    nav2_params = os.path.join(package_dir, 'config', 'nav2_params.yaml')
    rviz_config = os.path.join(package_dir, 'rviz', 'slam.rviz')

    map_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    use_ekf = LaunchConfiguration('use_ekf')
    clock_offset = LaunchConfiguration('clock_offset')

    map_server = LifecycleNode(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        namespace='',
        output='screen',
        parameters=[
            params_file,
            {
                'yaml_filename': map_file,
                'use_sim_time': False,
            },
        ],
    )
    amcl = LifecycleNode(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        namespace='',
        output='screen',
        parameters=[params_file, {'use_sim_time': False}],
    )
    localization_lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['map_server', 'amcl'],
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            description='Absolute path to a Nav2 map YAML file',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value=nav2_params,
            description='Absolute path to Nav2 parameters',
        ),
        DeclareLaunchArgument(
            'use_ekf',
            default_value='false',
            description='true: robot_localization EKF publishes '
                        'odom -> base_link; false: taken directly from '
                        '/utlidar/robot_odom',
        ),
        DeclareLaunchArgument(
            'clock_offset',
            default_value='auto',
            description="Robot-to-PC clock offset in seconds, or 'auto' to "
                        'measure it from /utlidar/robot_odom at startup',
        ),
        # 0. One clock offset for all /utlidar relays: the Go2 board clock
        #    is not synced to the PC and its offset changes between days.
        Node(
            package='simple_go2_slam',
            executable='clock_offset',
            name='clock_offset',
            parameters=[{
                'mode': PythonExpression([
                    "'auto' if '", clock_offset, "' == 'auto' else 'fixed'"
                ]),
                'fixed_offset_seconds': PythonExpression([
                    "0.0 if '", clock_offset, "' == 'auto' else float('",
                    clock_offset, "')"
                ]),
            }],
        ),
        Node(
            package='simple_go2_slam',
            executable='cloud_relay',
            name='cloud_relay',
        ),
        Node(
            package='simple_go2_slam',
            executable='odom_relay',
            name='odom_relay',
        ),
        Node(
            package='simple_go2_slam',
            executable='odom_to_tf',
            name='odom_to_tf',
            condition=UnlessCondition(use_ekf),
        ),
        Node(
            package='simple_go2_slam',
            executable='imu_relay',
            name='imu_relay',
            condition=IfCondition(use_ekf),
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            parameters=[os.path.join(package_dir, 'config', 'ekf.yaml')],
            condition=IfCondition(use_ekf),
        ),
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            remappings=[
                ('cloud_in', '/cloud_local'),
                ('scan', '/scan'),
            ],
            parameters=[os.path.join(
                package_dir, 'config', 'laserscan_params.yaml'
            )],
        ),
        # Green arrow at the robot's map -> base_link pose (/robot_marker).
        Node(
            package='simple_go2_slam',
            executable='robot_marker',
            name='robot_marker',
        ),
        # Green arrow at the 2D Goal Pose until the goal succeeds.
        Node(
            package='simple_go2_slam',
            executable='goal_marker',
            name='goal_marker',
        ),
        map_server,
        amcl,
        localization_lifecycle_manager,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('nav2_bringup'),
                'launch',
                'navigation_launch.py',
            )),
            launch_arguments={
                'use_sim_time': 'false',
                'params_file': params_file,
                'autostart': 'true',
            }.items(),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_navigation',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
