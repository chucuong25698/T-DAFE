#!/usr/bin/env python3
"""Launch SLAM and Nav2 for one TurtleBot3 namespace."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, GroupAction, TimerAction
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command, PythonExpression
from launch_ros.actions import Node, PushRosNamespace
from launch.conditions import IfCondition
import os
from ament_index_python.packages import get_package_share_directory


def launch_setup(context, *args, **kwargs):
    """Set up robot launch actions at runtime."""
    robot_name = LaunchConfiguration('namespace').perform(context)
    use_slam = LaunchConfiguration('use_slam')
    use_nav2 = LaunchConfiguration('use_nav2')
    use_sim_time = LaunchConfiguration('use_sim_time')
    nav2_bond_timeout = LaunchConfiguration('nav2_bond_timeout')
    nav2_use_composition = LaunchConfiguration('nav2_use_composition')

    turtlebot3_model = os.environ.get('TURTLEBOT3_MODEL', 'burger')

    # Get package directories
    turtlebot3_description = get_package_share_directory('turtlebot3_description')
    multi_robot_pkg = get_package_share_directory('multi_robot')

    nav2_launch_file = os.path.join(multi_robot_pkg, 'launch', 'navigation_launch.py')
    params_file = os.path.join(multi_robot_pkg, 'params', 'nav2_parmas.yaml')

    launch_actions = []

    # === Robot State Publisher ===
    urdf_file = os.path.join(
        turtlebot3_description, 'urdf', f'turtlebot3_{turtlebot3_model}.urdf'
    )

    robot_desc = Command([
        'xacro ',
        urdf_file,
        ' namespace:=',
        PythonExpression(['"', robot_name, '" + "/" if "', robot_name, '" != "" else ""']),
    ])

    rsp_params = {'robot_description': robot_desc}

    robot_state_pub = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            rsp_params,
            {'use_sim_time': use_sim_time}
        ],
        remappings=[
            ('joint_states', 'joint_states'),
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
        ]
    )

    # === SLAM Toolbox ===
    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        namespace=robot_name,
        name='slam_toolbox',
        output='screen',
        condition=IfCondition(use_slam),
        parameters=[{
            'use_sim_time': use_sim_time,
            'scan_topic': 'scan',
            'odom_topic': 'odom',
            'map_frame': f'{robot_name}/map',
            'base_frame': f'{robot_name}/base_footprint',
            'odom_frame': f'{robot_name}/odom',
            'map_persist_mode': True,
            'solver_plugin': 'solver_plugins::CeresSolver',
            'ceres_linear_solver_type': 'SPARSE_NORMAL_CHOLESKY',
            'ceres_linear_solver_threads': 1,
            'ceres_threads': 1,
            'map_update_interval': 1.0,
            'minimum_travel_distance': 0.1,
            'minimum_travel_heading': 0.1,
            'resolution': 0.05,
            'transform_timeout': 1.0,
            'min_laser_range': 0.2,
            'max_laser_range': 12.0,
            'transform_publish_period': 0.02,
            'tf_buffer_duration': 20.0,
            'queue_size': 50,
            'tf_use_dynamic_server': True,
        }],
        remappings=[
            ('scan', 'scan'),
            ('/map', f'/{robot_name}/map'),
            ('/map_metadata', f'/{robot_name}/map_metadata'),
            ('pose', f'{robot_name}/pose'),
            ('entropy', f'{robot_name}/entropy'),
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
        ]
    )

    # === Nav2 Stack via navigation_launch.py ===
    nav2_include = GroupAction(
        condition=IfCondition(use_nav2),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_launch_file),
                launch_arguments={
                    'namespace': robot_name,
                    'use_sim_time': use_sim_time,
                    'autostart': 'True',
                    'params_file': params_file,
                    'use_composition': nav2_use_composition,
                    'container_name': 'nav2_container',
                    'use_respawn': 'False',
                    'bond_timeout': nav2_bond_timeout,
                }.items()
            )
        ]
    )

    robot_group = GroupAction([
        PushRosNamespace(robot_name),
        robot_state_pub,
        TimerAction(period=2.0, actions=[slam_toolbox]),
    ])

    nav2_group = TimerAction(period=5.0, actions=[nav2_include])

    launch_actions.append(robot_group)
    launch_actions.append(nav2_group)

    return launch_actions


def generate_launch_description():
    """Generate launch description for a single robot with SLAM + Nav2."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='tb1',
            description='Robot namespace (e.g. tb1, tb2, tb3)',
        ),
        DeclareLaunchArgument(
            'use_slam', default_value='true',
            description='Enable SLAM for the robot',
        ),
        DeclareLaunchArgument(
            'use_nav2', default_value='true',
            description='Enable Nav2 navigation for the robot',
        ),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use simulation time',
        ),
        DeclareLaunchArgument(
            'nav2_bond_timeout', default_value='15.0',
            description='Seconds to wait for Nav2 lifecycle bonds',
        ),
        DeclareLaunchArgument(
            'nav2_use_composition', default_value='false',
            description=(
                'Run Nav2 in a component container. Disabled by default for '
                'reliable multi-robot startup under load'
            ),
        ),
        OpaqueFunction(function=launch_setup)
    ])
