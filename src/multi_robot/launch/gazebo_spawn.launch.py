#!/usr/bin/env python3
"""Launch Gazebo and spawn configured TurtleBot3 robots."""

import os

from ament_index_python.packages import get_package_share_directory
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

# Delay (seconds) between spawning each robot to avoid race conditions.
SPAWN_DELAY_S = 1.0

# Default spawn positions: robot_name -> (x, y, z)
# Row along y=0, spaced 1 m apart on x-axis.
DEFAULT_POSITIONS: dict[str, tuple[float, float, float]] = {
    'tb1': (0.0, 0.0, 0.1),
    'tb2': (1.0, 0.0, 0.1),
    'tb3': (2.0, 0.0, 0.1),
    'tb4': (0.0, 1.0, 0.1),
    'tb5': (1.0, 1.0, 0.1),
    'tb6': (1.0, 2.0, 0.1),
}


def _model_path(pkg_share: str, robot_name: str) -> str:
    """Return absolute path to the robot's SDF model file."""
    return os.path.join(pkg_share, 'models', f'model_{robot_name}.sdf')


def _world_path(pkg_share: str, world_name: str) -> str:
    """Return absolute path to the world's file."""
    return os.path.join(pkg_share, 'worlds', world_name, 'model.sdf')


def launch_setup(context, *args, **kwargs):
    robots_str: str = LaunchConfiguration('robots').perform(context)
    world: str = LaunchConfiguration('world').perform(context)
    seed: str = LaunchConfiguration('seed').perform(context)

    robot_list = [r.strip() for r in robots_str.split(',') if r.strip()]

    multi_robot_pkg = get_package_share_directory('multi_robot')

    # ── 1. Gazebo (gzserver + gzclient sequentially) ───────────────────────
    gazebo_ros_pkg = get_package_share_directory('gazebo_ros')
    empty_world = os.path.join(gazebo_ros_pkg, 'worlds', 'empty.world')

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_pkg, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={
            'world': empty_world,
            'seed': seed,
            'verbose': 'true',
        }.items(),
        condition=IfCondition(LaunchConfiguration('server')),
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_pkg, 'launch', 'gzclient.launch.py')
        ),
        launch_arguments={'verbose': 'true'}.items(),
        condition=IfCondition(LaunchConfiguration('gui')),
    )

    actions = [gzserver, gzclient]

    # ── 2. Spawn robots with staggered delays ──────────────────────────────
    for idx, robot_name in enumerate(robot_list):
        pos = DEFAULT_POSITIONS.get(robot_name, (float(idx), 0.0, 0.1))
        x, y, z = pos
        sdf = _model_path(multi_robot_pkg, robot_name)

        spawn_node = Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            name=f'spawn_{robot_name}',
            output='screen',
            arguments=[
                '-entity', robot_name,
                '-file', sdf,
                '-x', str(x),
                '-y', str(y),
                '-z', str(z),
                '-robot_namespace', robot_name,
                '-timeout', '120',
            ],
        )

        # Stagger spawns: first robot after 5 s (Gazebo init), then +5 s each.
        delay = 2.0 + idx * SPAWN_DELAY_S
        actions.append(TimerAction(period=delay, actions=[spawn_node]))

    spawn_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name=f'spawn_{world}',
        output='screen',
        arguments=[
            '-entity', world,
            '-file', _world_path(multi_robot_pkg, world),
            '-x', str(0.0),
            '-y', str(0.0),
            '-z', str(0.0),
            '-robot_namespace', world,
            '-timeout', '120',
        ],
    )

    actions.append(TimerAction(period=2.0, actions=[spawn_node]))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robots',
            default_value='tb1,tb2,tb3',
            description='Comma-separated list of robot namespaces to spawn',
        ),
        DeclareLaunchArgument(
            'world',
            default_value='turtlebot3_house',
            description='Gazebo world name (without .world extension)',
        ),
        DeclareLaunchArgument(
            'seed',
            default_value='0',
            description='Random seed passed to gzserver for reproducible physics',
        ),
        DeclareLaunchArgument(
            'server',
            default_value='true',
            description='Set "false" to skip launching gzserver',
        ),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            description='Set "false" to skip launching gzclient (headless mode)',
        ),
        OpaqueFunction(function=launch_setup),
    ])
