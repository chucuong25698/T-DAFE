import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
    OpaqueFunction, TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _delayed_actions(context):
    multi_robot_share = get_package_share_directory('multi_robot')
    bringup_share = get_package_share_directory('fl_dag_bringup')

    robots = [
        robot.strip()
        for robot in LaunchConfiguration('robots').perform(context).split(',')
        if robot.strip()
    ]
    stack_start_delay = float(
        LaunchConfiguration('stack_start_delay').perform(context)
    )
    robot_start_stagger = float(
        LaunchConfiguration('robot_start_stagger').perform(context)
    )
    experiment_start_delay_value = LaunchConfiguration(
        'experiment_start_delay'
    ).perform(context)
    if experiment_start_delay_value.lower() == 'auto':
        experiment_start_delay = (
            stack_start_delay
            + max(0, len(robots) - 1) * robot_start_stagger
            + float(LaunchConfiguration(
                'nav2_ready_settle_delay'
            ).perform(context))
        )
    else:
        experiment_start_delay = float(experiment_start_delay_value)

    robot_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(multi_robot_share, 'launch', 'multi_robots_complete.launch.py')
        ),
        launch_arguments={
            'robots': LaunchConfiguration('robots'),
            'use_sim_time': 'true',
            'enable_map_merge': LaunchConfiguration('enable_map_merge'),
            'bridge_robot_base_tf': LaunchConfiguration('bridge_robot_base_tf'),
            'robot_start_stagger': LaunchConfiguration('robot_start_stagger'),
            'shared_start_delay': LaunchConfiguration('shared_start_delay'),
            'nav2_bond_timeout': LaunchConfiguration('nav2_bond_timeout'),
            'nav2_use_composition': LaunchConfiguration(
                'nav2_use_composition'
            ),
        }.items(),
    )
    experiment = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'experiment.launch.py')
        ),
        launch_arguments={
            'robots': LaunchConfiguration('robots'),
            'run_id': LaunchConfiguration('run_id'),
            'attempt_id': LaunchConfiguration('attempt_id'),
            'output_dir': LaunchConfiguration('output_dir'),
            'map_id': LaunchConfiguration('map_id'),
            'baseline_id': LaunchConfiguration('baseline_id'),
            'network_profile': LaunchConfiguration('network_profile'),
            'seed': LaunchConfiguration('seed'),
            'timeout_seconds': LaunchConfiguration('timeout_seconds'),
            'coverage_threshold': LaunchConfiguration('coverage_threshold'),
            'no_frontier_hold_time': LaunchConfiguration('no_frontier_hold_time'),
            'startup_grace_seconds': LaunchConfiguration('startup_grace_seconds'),
            'reconnect_settle_time': LaunchConfiguration('reconnect_settle_time'),
            'allocator_start_timeout_seconds': LaunchConfiguration(
                'allocator_start_timeout_seconds'
            ),
            'continue_on_partial_allocator_start': LaunchConfiguration(
                'continue_on_partial_allocator_start'
            ),
            'return_timeout_seconds': LaunchConfiguration('return_timeout_seconds'),
            'stationary_timeout_seconds': LaunchConfiguration(
                'stationary_timeout_seconds'
            ),
            'fail_on_robot_stall': LaunchConfiguration('fail_on_robot_stall'),
            'wait_for_return': LaunchConfiguration('wait_for_return'),
            'return_delay_s': LaunchConfiguration('return_delay_s'),
            'return_retry_delay_s': LaunchConfiguration('return_retry_delay_s'),
            'return_max_retries': LaunchConfiguration('return_max_retries'),
            'return_tolerance_m': LaunchConfiguration('return_tolerance_m'),
            'movement_epsilon_m': LaunchConfiguration('movement_epsilon_m'),
            'activity_sample_period_s': LaunchConfiguration('activity_sample_period_s'),
            'enable_territory_visualizer': LaunchConfiguration('enable_territory_visualizer'),
            'min_goal_distance_m': LaunchConfiguration('min_goal_distance_m'),
            'allow_remote_frontier_fallback': LaunchConfiguration(
                'allow_remote_frontier_fallback'
            ),
            'free_space_filter_enabled': LaunchConfiguration(
                'free_space_filter_enabled'
            ),
            'free_space_radius_cells': LaunchConfiguration(
                'free_space_radius_cells'
            ),
            'frontier_validation_period_s': LaunchConfiguration(
                'frontier_validation_period_s'
            ),
            'require_team_ready': LaunchConfiguration('require_team_ready'),
            'match_radius': LaunchConfiguration('match_radius'),
            'region_sigma': LaunchConfiguration('region_sigma'),
        }.items(),
    )
    physics_rate = ExecuteProcess(
        cmd=['gz', 'physics', '-u', LaunchConfiguration('physics_update_rate')],
        output='screen',
    )
    return [
        TimerAction(period=stack_start_delay, actions=[robot_stack]),
        TimerAction(period=experiment_start_delay, actions=[experiment]),
        TimerAction(
            period=float(LaunchConfiguration(
                'physics_start_delay'
            ).perform(context)),
            actions=[physics_rate],
        ),
    ]


def generate_launch_description():
    multi_robot_share = get_package_share_directory('multi_robot')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(multi_robot_share, 'launch', 'gazebo_spawn.launch.py')
        ),
        launch_arguments={
            'robots': LaunchConfiguration('robots'),
            'world': LaunchConfiguration('map_id'),
            'seed': LaunchConfiguration('seed'),
            'gui': LaunchConfiguration('gui'),
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='tb1,tb2'),
        DeclareLaunchArgument('run_id', default_value='debug_full_run'),
        DeclareLaunchArgument('attempt_id', default_value='attempt_001'),
        DeclareLaunchArgument('output_dir', default_value='results'),
        DeclareLaunchArgument('map_id', default_value='wall_5'),
        DeclareLaunchArgument('baseline_id', default_value='B6'),
        DeclareLaunchArgument('network_profile', default_value='N0'),
        DeclareLaunchArgument('match_radius', default_value='0.50'),
        DeclareLaunchArgument('region_sigma', default_value='2.0'),
        DeclareLaunchArgument('seed', default_value='2'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('stack_start_delay', default_value='1.0'),
        DeclareLaunchArgument('experiment_start_delay', default_value='auto'),
        DeclareLaunchArgument('nav2_ready_settle_delay', default_value='15.0'),
        DeclareLaunchArgument('timeout_seconds', default_value='900.0'),
        DeclareLaunchArgument('coverage_threshold', default_value='0.90'),
        DeclareLaunchArgument('no_frontier_hold_time', default_value='25.0'),
        DeclareLaunchArgument('startup_grace_seconds', default_value='20.0'),
        DeclareLaunchArgument('reconnect_settle_time', default_value='45.0'),
        DeclareLaunchArgument('allocator_start_timeout_seconds', default_value='120.0'),
        DeclareLaunchArgument(
            'continue_on_partial_allocator_start', default_value='true'
        ),
        DeclareLaunchArgument('return_timeout_seconds', default_value='180.0'),
        DeclareLaunchArgument('stationary_timeout_seconds', default_value='60.0'),
        DeclareLaunchArgument('fail_on_robot_stall', default_value='true'),
        DeclareLaunchArgument('wait_for_return', default_value='true'),
        DeclareLaunchArgument('return_delay_s', default_value='1.0'),
        DeclareLaunchArgument('return_retry_delay_s', default_value='2.0'),
        DeclareLaunchArgument('return_max_retries', default_value='3'),
        DeclareLaunchArgument('return_tolerance_m', default_value='0.30'),
        DeclareLaunchArgument('movement_epsilon_m', default_value='0.02'),
        DeclareLaunchArgument('activity_sample_period_s', default_value='1.0'),
        DeclareLaunchArgument('enable_territory_visualizer', default_value='false'),
        DeclareLaunchArgument('min_goal_distance_m', default_value='0.50'),
        DeclareLaunchArgument('allow_remote_frontier_fallback', default_value='true'),
        DeclareLaunchArgument('free_space_filter_enabled', default_value='true'),
        DeclareLaunchArgument('free_space_radius_cells', default_value='3'),
        DeclareLaunchArgument('frontier_validation_period_s', default_value='0.25'),
        DeclareLaunchArgument('enable_map_merge', default_value='true'),
        DeclareLaunchArgument('bridge_robot_base_tf', default_value='true'),
        DeclareLaunchArgument('robot_start_stagger', default_value='10.0'),
        DeclareLaunchArgument('shared_start_delay', default_value='auto'),
        DeclareLaunchArgument('nav2_bond_timeout', default_value='15.0'),
        DeclareLaunchArgument('nav2_use_composition', default_value='false'),
        DeclareLaunchArgument('require_team_ready', default_value='true'),
        DeclareLaunchArgument('physics_update_rate', default_value='1000'),
        DeclareLaunchArgument('physics_start_delay', default_value='5.0'),
        gazebo,
        OpaqueFunction(function=_delayed_actions),
    ])
