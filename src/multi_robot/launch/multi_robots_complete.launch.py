#!/usr/bin/env python3
"""Launch SLAM, Nav2, explore_lite and map merge for multiple robots."""

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def launch_setup(context, *args, **kwargs):
    robots_str: str = LaunchConfiguration('robots').perform(context)
    use_slam: str = LaunchConfiguration('use_slam').perform(context)
    use_nav2: str = LaunchConfiguration('use_nav2').perform(context)
    use_sim_time: str = LaunchConfiguration('use_sim_time').perform(context)
    nav2_use_composition = LaunchConfiguration(
        'nav2_use_composition'
    ).perform(context)
    bridge_robot_base_tf = (
        LaunchConfiguration('bridge_robot_base_tf').perform(context).lower() == 'true'
    )
    robot_start_stagger = float(
        LaunchConfiguration('robot_start_stagger').perform(context)
    )
    shared_start_delay_value = LaunchConfiguration(
        'shared_start_delay'
    ).perform(context)

    robot_list = [r.strip() for r in robots_str.split(',') if r.strip()]
    if shared_start_delay_value.lower() == 'auto':
        shared_start_delay = (
            max(0, len(robot_list) - 1) * robot_start_stagger + 12.0
        )
    else:
        shared_start_delay = float(shared_start_delay_value)

    multi_robot_pkg = get_package_share_directory('multi_robot')
    single_robot_launch = os.path.join(
        multi_robot_pkg, 'launch', 'multi_robot_complete.launch.py'
    )

    actions = []
    for index, robot_name in enumerate(robot_list):
        include = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(single_robot_launch),
            launch_arguments={
                'namespace': robot_name,
                'use_slam': use_slam,
                'use_nav2': use_nav2,
                'use_sim_time': use_sim_time,
                'nav2_bond_timeout': LaunchConfiguration(
                    'nav2_bond_timeout'
                ).perform(context),
                'nav2_use_composition': nav2_use_composition,
            }.items(),
        )
        actions.append(TimerAction(
            period=max(0.0, index * robot_start_stagger),
            actions=[include],
        ))

    # ros2 run multi_robot map_tf_broadcaster
    map_tf_broadcaster = Node(
        package='multi_robot',
        executable='map_tf_broadcaster',
        name='map_tf_broadcaster',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time.lower() == 'true',
            'robots': robots_str,
            'bridge_robot_base_tf': bridge_robot_base_tf,
        }],
    )
    actions.append(TimerAction(
        period=shared_start_delay,
        actions=[map_tf_broadcaster],
    ))

    # ros2 launch merge_map merge_map_launch.py num_robots:=N topic_prefix:=tb
    merge_map_pkg = get_package_share_directory('merge_map')
    merge_map_launch = os.path.join(merge_map_pkg, 'launch', 'merge_map_launch.py')
    merge_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(merge_map_launch),
        launch_arguments={
            'num_robots': str(len(robot_list)),
            'topic_prefix': 'tb',
            'use_sim_time': use_sim_time,
            'launch_rviz': 'false',
        }.items(),
        condition=IfCondition(LaunchConfiguration('enable_map_merge')),
    )
    actions.append(TimerAction(
        period=shared_start_delay,
        actions=[merge_include],
    ))

    explore_pkg = get_package_share_directory('explore_lite')
    explore_launch = os.path.join(explore_pkg, 'launch', 'explore.launch.py')

    for robot_name in robot_list:
        explore_include = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(explore_launch),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'robot_namespace': robot_name,
            }.items(),
        )
        actions.append(explore_include)

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robots',
            default_value='tb1,tb2,tb3,tb4,tb5,tb6',
            description='Comma-separated list of robot namespaces, e.g. tb1,tb2,tb3',
        ),
        DeclareLaunchArgument(
            'use_slam',
            default_value='true',
            description='Enable SLAM for all robots',
        ),
        DeclareLaunchArgument(
            'use_nav2',
            default_value='true',
            description='Enable Nav2 navigation for all robots',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock',
        ),
        DeclareLaunchArgument(
            'enable_map_merge',
            default_value='true',
            description='Enable optional merged-map visualization pipeline',
        ),
        DeclareLaunchArgument(
            'bridge_robot_base_tf',
            default_value='true',
            description='Relay each namespaced robot TF tree onto global /tf topics',
        ),
        DeclareLaunchArgument(
            'robot_start_stagger',
            default_value='10.0',
            description='Delay between starting consecutive robot stacks',
        ),
        DeclareLaunchArgument(
            'shared_start_delay',
            default_value='auto',
            description=(
                'Delay before TF bridge/map merge; auto waits for the last '
                'robot stack startup window'
            ),
        ),
        DeclareLaunchArgument(
            'nav2_bond_timeout',
            default_value='15.0',
            description='Seconds to wait for Nav2 lifecycle bonds',
        ),
        DeclareLaunchArgument(
            'nav2_use_composition',
            default_value='false',
            description=(
                'Run each robot Nav2 stack in a component container; '
                'non-composed mode is safer for concurrent startup'
            ),
        ),
        OpaqueFunction(function=launch_setup),
    ])
