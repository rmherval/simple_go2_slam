import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LifecycleNode, Node


CONTROLLERS = ('dwb', 'rpp', 'mppi')
CONTROLLER_FILE = os.path.expanduser('~/.ros/nav2_controller')


def _write_params(context, package_dir):
    """Return a params file with the chosen controller and top speed.

    dwb keeps controller_server.FollowPath from params_file as is; rpp and
    mppi replace that block with config/controller_<name>.yaml. max_vel is
    applied to every controller and to the velocity smoother so runs are
    comparable.
    """
    controller = LaunchConfiguration('controller').perform(context).lower()
    if controller not in CONTROLLERS:
        raise RuntimeError(
            f"controller must be one of {CONTROLLERS}, got '{controller}'"
        )
    max_vel = float(LaunchConfiguration('max_vel').perform(context))
    with open(LaunchConfiguration('params_file').perform(context)) as f:
        params = yaml.safe_load(f)

    ctrl = params['controller_server']['ros__parameters']
    if controller != 'dwb':
        path = os.path.join(
            package_dir, 'config', f'controller_{controller}.yaml'
        )
        with open(path) as f:
            ctrl['FollowPath'] = yaml.safe_load(f)['FollowPath']
    follow = ctrl['FollowPath']
    if controller == 'dwb':
        follow['max_vel_x'] = max_vel
        follow['max_speed_xy'] = max_vel
    elif controller == 'rpp':
        follow['desired_linear_vel'] = max_vel
    else:
        follow['vx_max'] = max_vel

    smoother = params['velocity_smoother']['ros__parameters']
    smoother['max_velocity'][0] = max_vel
    smoother['min_velocity'][0] = -max_vel

    # nav_metrics reads this to label its CSV rows with the controller.
    os.makedirs(os.path.dirname(CONTROLLER_FILE), exist_ok=True)
    with open(CONTROLLER_FILE, 'w') as f:
        f.write(controller + '\n')

    out = tempfile.NamedTemporaryFile(
        mode='w', prefix=f'nav2_params_{controller}_', suffix='.yaml',
        delete=False,
    )
    yaml.safe_dump(params, out, sort_keys=False)
    out.close()
    print(f'[navigation.launch] controller={controller} '
          f'({follow["plugin"]}), max_vel={max_vel} m/s, params: {out.name}')
    return out.name


def _nav2_nodes(context, package_dir):
    params_file = _write_params(context, package_dir)
    map_file = LaunchConfiguration('map')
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
    nav2 = IncludeLaunchDescription(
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
    )
    return [map_server, amcl, localization_lifecycle_manager, nav2]


def generate_launch_description():
    package_dir = get_package_share_directory('simple_go2_slam')
    nav2_params = os.path.join(package_dir, 'config', 'nav2_params.yaml')
    rviz_config = os.path.join(package_dir, 'rviz', 'slam.rviz')

    use_ekf = LaunchConfiguration('use_ekf')
    clock_offset = LaunchConfiguration('clock_offset')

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
            'controller',
            default_value='dwb',
            description='Local controller: dwb (DWB, from params_file), '
                        'rpp (Regulated Pure Pursuit) or mppi (MPPI)',
        ),
        DeclareLaunchArgument(
            'max_vel',
            default_value='0.20',
            description='Top forward speed in m/s, applied to the chosen '
                        'controller and the velocity smoother',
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
        # map_server, AMCL and the Nav2 stack, with the chosen controller.
        OpaqueFunction(function=_nav2_nodes, args=[package_dir]),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_navigation',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
