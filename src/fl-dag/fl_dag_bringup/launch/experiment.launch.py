import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


NETWORK_PROFILES = {
    'N0': {'loss_rate': '0.0', 'delay_ms': '0.0', 'jitter_ms': '0.0', 'blackout_windows': ''},
    'N1': {'loss_rate': '0.05', 'delay_ms': '75.0', 'jitter_ms': '25.0', 'blackout_windows': ''},
    'N2': {'loss_rate': '0.15', 'delay_ms': '200.0', 'jitter_ms': '100.0', 'blackout_windows': ''},
    'N3': {'loss_rate': '0.30', 'delay_ms': '500.0', 'jitter_ms': '300.0', 'blackout_windows': ''},
    'N4': {
        'loss_rate': '0.15', 'delay_ms': '200.0', 'jitter_ms': '100.0',
        'blackout_windows': '60-90,180-220',
    },
}


BASELINE_PROFILES = {
    'B0': {
        'transport_mode': 'no_sharing', 'enable_recovery': 'false',
        'enable_basic_selector': 'true', 'enable_decision_selector': 'false',
        'enable_territory_memory': 'false', 'allow_orphan_events': 'false',
    },
    'B1': {
        'transport_mode': 'goal_only', 'enable_recovery': 'false',
        'enable_basic_selector': 'true', 'enable_decision_selector': 'false',
        'enable_territory_memory': 'false', 'allow_orphan_events': 'true',
    },
    'B2': {
        'transport_mode': 'timestamp_table', 'enable_recovery': 'false',
        'enable_basic_selector': 'true', 'enable_decision_selector': 'false',
        'enable_territory_memory': 'false', 'allow_orphan_events': 'true',
    },
    'B3': {
        'transport_mode': 'dag', 'enable_recovery': 'true',
        'enable_basic_selector': 'true', 'enable_decision_selector': 'false',
        'enable_territory_memory': 'false', 'allow_orphan_events': 'false',
    },
    'B4': {
        'transport_mode': 'dag', 'enable_recovery': 'true',
        'enable_basic_selector': 'false', 'enable_decision_selector': 'true',
        'enable_territory_memory': 'false', 'allow_orphan_events': 'false',
        'w_region': '0.0', 'w_heading': '0.0',
    },
    'B5': {
        'transport_mode': 'timestamp_table', 'enable_recovery': 'false',
        'enable_basic_selector': 'false', 'enable_decision_selector': 'true',
        'enable_territory_memory': 'true', 'allow_orphan_events': 'true',
    },
    'B6': {
        'transport_mode': 'dag', 'enable_recovery': 'true',
        'enable_basic_selector': 'false', 'enable_decision_selector': 'true',
        'enable_territory_memory': 'true', 'allow_orphan_events': 'false',
    },
    'B7': {
        'transport_mode': 'timestamp_table', 'enable_recovery': 'false',
        'enable_basic_selector': 'true', 'enable_decision_selector': 'false',
        'enable_territory_memory': 'false', 'allow_orphan_events': 'true',
    },
    'B8': {
        'transport_mode': 'goal_only', 'enable_recovery': 'false',
        'enable_basic_selector': 'true', 'enable_decision_selector': 'false',
        'enable_territory_memory': 'false', 'allow_orphan_events': 'true',
    },
    'CRESR_P': {
        'transport_mode': 'no_sharing', 'enable_recovery': 'false',
        'enable_basic_selector': 'false', 'enable_cresr_selector': 'true',
        'enable_decision_selector': 'false',
        'enable_territory_memory': 'false', 'allow_orphan_events': 'false',
    },
}


def _resolve_auto(value: str, fallback: str) -> str:
    return fallback if str(value).lower() == 'auto' else str(value)


def launch_setup(context, *args, **kwargs):
    robots = [
        item.strip() for item in LaunchConfiguration('robots').perform(context).split(',')
        if item.strip()
    ]
    run_id = LaunchConfiguration('run_id').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    baseline_id = LaunchConfiguration('baseline_id').perform(context)
    network_profile = LaunchConfiguration('network_profile').perform(context)
    if baseline_id not in BASELINE_PROFILES:
        raise RuntimeError(f'Unknown baseline_id={baseline_id}')
    if network_profile not in NETWORK_PROFILES:
        raise RuntimeError(f'Unknown network_profile={network_profile}')
    baseline = BASELINE_PROFILES[baseline_id]
    network = NETWORK_PROFILES[network_profile]
    loss_rate = _resolve_auto(LaunchConfiguration('loss_rate').perform(context), network['loss_rate'])
    delay_ms = _resolve_auto(LaunchConfiguration('delay_ms').perform(context), network['delay_ms'])
    jitter_ms = _resolve_auto(LaunchConfiguration('jitter_ms').perform(context), network['jitter_ms'])
    blackout_windows = _resolve_auto(
        LaunchConfiguration('blackout_windows').perform(context),
        network['blackout_windows'],
    )
    actions = []
    robot_launch = os.path.join(
        get_package_share_directory('fl_dag'), 'launch', 'fl_dag_robot.launch.py'
    )
    for robot in robots:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(robot_launch),
            launch_arguments={
                'robot_id': robot,
                'run_id': run_id,
                'attempt_id': LaunchConfiguration('attempt_id').perform(context),
                'use_sim_time': use_sim_time,
                'map_frame': f'{robot}/map',
                'base_frame': f'{robot}/base_footprint',
                'robots': ','.join(robots),
                'block_period': LaunchConfiguration('block_period').perform(context),
                'max_events_per_block': LaunchConfiguration('max_events_per_block').perform(context),
                'parent_head_limit': LaunchConfiguration('parent_head_limit').perform(context),
                'max_retries': LaunchConfiguration('max_retries').perform(context),
                'region_sigma': LaunchConfiguration('region_sigma').perform(context),
                'transport_mode': baseline['transport_mode'],
                'allow_orphan_events': baseline['allow_orphan_events'],
                'enable_recovery': baseline['enable_recovery'],
                'enable_basic_selector': baseline['enable_basic_selector'],
                'enable_cresr_selector': baseline.get('enable_cresr_selector', 'false'),
                'enable_decision_selector': baseline['enable_decision_selector'],
                'enable_territory_memory': baseline['enable_territory_memory'],
                'territory_update_period': LaunchConfiguration('territory_update_period').perform(context),
                'selection_period': LaunchConfiguration('selection_period').perform(context),
                'failure_cooldown_s': LaunchConfiguration('failure_cooldown_s').perform(context),
                'local_goal_frames_only': LaunchConfiguration('local_goal_frames_only').perform(context),
                'allow_remote_frontier_fallback': LaunchConfiguration(
                    'allow_remote_frontier_fallback'
                ).perform(context),
                'free_space_filter_enabled': LaunchConfiguration(
                    'free_space_filter_enabled'
                ).perform(context),
                'free_space_radius_cells': LaunchConfiguration(
                    'free_space_radius_cells'
                ).perform(context),
                'frontier_validation_period_s': LaunchConfiguration(
                    'frontier_validation_period_s'
                ).perform(context),
                'min_goal_distance_m': LaunchConfiguration('min_goal_distance_m').perform(context),
                'require_team_ready': LaunchConfiguration('require_team_ready').perform(context),
                'return_delay_s': LaunchConfiguration('return_delay_s').perform(context),
                'return_retry_delay_s': LaunchConfiguration(
                    'return_retry_delay_s'
                ).perform(context),
                'return_max_retries': LaunchConfiguration('return_max_retries').perform(context),
                'return_tolerance_m': LaunchConfiguration('return_tolerance_m').perform(context),
                'w_region': baseline.get('w_region', '1.0'),
                'w_heading': baseline.get('w_heading', '0.5'),
            }.items(),
        ))

    evaluation_launch = os.path.join(
        get_package_share_directory('fl_dag_eval'), 'launch', 'evaluation.launch.py'
    )
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(evaluation_launch),
        launch_arguments={
            'run_id': run_id,
            'attempt_id': LaunchConfiguration('attempt_id').perform(context),
            'output_dir': LaunchConfiguration('output_dir').perform(context),
            'robots': ','.join(robots),
            'use_sim_time': use_sim_time,
            'seed': LaunchConfiguration('seed').perform(context),
            'map_id': LaunchConfiguration('map_id').perform(context),
            'baseline_id': LaunchConfiguration('baseline_id').perform(context),
            'network_profile': network_profile,
            'block_period': LaunchConfiguration('block_period').perform(context),
            'max_events_per_block': LaunchConfiguration('max_events_per_block').perform(context),
            'parent_head_limit': LaunchConfiguration('parent_head_limit').perform(context),
            'max_retries': LaunchConfiguration('max_retries').perform(context),
            'match_radius': LaunchConfiguration('match_radius').perform(context),
            'region_sigma': LaunchConfiguration('region_sigma').perform(context),
            'loss_rate': loss_rate,
            'delay_ms': delay_ms,
            'jitter_ms': jitter_ms,
            'blackout_windows': blackout_windows,
            'timeout_seconds': LaunchConfiguration('timeout_seconds').perform(context),
            'coverage_threshold': LaunchConfiguration('coverage_threshold').perform(context),
            'stop_on_no_frontiers': LaunchConfiguration('stop_on_no_frontiers').perform(context),
            'no_frontier_hold_time': LaunchConfiguration('no_frontier_hold_time').perform(context),
            'startup_grace_seconds': LaunchConfiguration('startup_grace_seconds').perform(context),
            'success_requires_coverage': LaunchConfiguration('success_requires_coverage').perform(context),
            'reconnect_settle_time': LaunchConfiguration('reconnect_settle_time').perform(context),
            'allocator_start_timeout_seconds': LaunchConfiguration(
                'allocator_start_timeout_seconds'
            ).perform(context),
            'continue_on_partial_allocator_start': LaunchConfiguration(
                'continue_on_partial_allocator_start'
            ).perform(context),
            'wait_for_return': LaunchConfiguration('wait_for_return').perform(context),
            'return_timeout_seconds': LaunchConfiguration(
                'return_timeout_seconds'
            ).perform(context),
            'movement_epsilon_m': LaunchConfiguration('movement_epsilon_m').perform(context),
            'stationary_timeout_seconds': LaunchConfiguration(
                'stationary_timeout_seconds'
            ).perform(context),
            'activity_sample_period_s': LaunchConfiguration(
                'activity_sample_period_s'
            ).perform(context),
            'fail_on_robot_stall': LaunchConfiguration('fail_on_robot_stall').perform(context),
            'return_delay_s': LaunchConfiguration('return_delay_s').perform(context),
            'return_retry_delay_s': LaunchConfiguration(
                'return_retry_delay_s'
            ).perform(context),
            'return_max_retries': LaunchConfiguration('return_max_retries').perform(context),
            'return_tolerance_m': LaunchConfiguration('return_tolerance_m').perform(context),
            'summary_delay_s': LaunchConfiguration('summary_delay_s').perform(context),
            'enable_territory_visualizer': LaunchConfiguration('enable_territory_visualizer').perform(context),
            'territory_viz_period': LaunchConfiguration('territory_viz_period').perform(context),
            'failure_cooldown_s': LaunchConfiguration('failure_cooldown_s').perform(context),
            'local_goal_frames_only': LaunchConfiguration('local_goal_frames_only').perform(context),
            'allow_remote_frontier_fallback': LaunchConfiguration(
                'allow_remote_frontier_fallback'
            ).perform(context),
            'free_space_filter_enabled': LaunchConfiguration(
                'free_space_filter_enabled'
            ).perform(context),
            'free_space_radius_cells': LaunchConfiguration(
                'free_space_radius_cells'
            ).perform(context),
            'frontier_validation_period_s': LaunchConfiguration(
                'frontier_validation_period_s'
            ).perform(context),
            'min_goal_distance_m': LaunchConfiguration('min_goal_distance_m').perform(context),
            'require_team_ready': LaunchConfiguration('require_team_ready').perform(context),
        }.items(),
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robots', default_value='tb1,tb2,tb3'),
        DeclareLaunchArgument('run_id', default_value='debug_run'),
        DeclareLaunchArgument('attempt_id', default_value='attempt_001'),
        DeclareLaunchArgument('output_dir', default_value='results'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('seed', default_value='0'),
        DeclareLaunchArgument('map_id', default_value='unknown'),
        DeclareLaunchArgument('baseline_id', default_value='B4'),
        DeclareLaunchArgument('network_profile', default_value='N0'),
        DeclareLaunchArgument('loss_rate', default_value='auto'),
        DeclareLaunchArgument('delay_ms', default_value='auto'),
        DeclareLaunchArgument('jitter_ms', default_value='auto'),
        DeclareLaunchArgument('blackout_windows', default_value='auto'),
        DeclareLaunchArgument('block_period', default_value='1.0'),
        DeclareLaunchArgument('max_events_per_block', default_value='10'),
        DeclareLaunchArgument('parent_head_limit', default_value='8'),
        DeclareLaunchArgument('max_retries', default_value='3'),
        DeclareLaunchArgument('match_radius', default_value='0.50'),
        DeclareLaunchArgument('region_sigma', default_value='2.0'),
        DeclareLaunchArgument('timeout_seconds', default_value='900.0'),
        DeclareLaunchArgument('coverage_threshold', default_value='0.90'),
        DeclareLaunchArgument('stop_on_no_frontiers', default_value='true'),
        DeclareLaunchArgument('no_frontier_hold_time', default_value='25.0'),
        DeclareLaunchArgument('startup_grace_seconds', default_value='20.0'),
        DeclareLaunchArgument('success_requires_coverage', default_value='true'),
        DeclareLaunchArgument('reconnect_settle_time', default_value='45.0'),
        DeclareLaunchArgument('allocator_start_timeout_seconds', default_value='120.0'),
        DeclareLaunchArgument(
            'continue_on_partial_allocator_start', default_value='true'
        ),
        DeclareLaunchArgument('wait_for_return', default_value='true'),
        DeclareLaunchArgument('return_timeout_seconds', default_value='180.0'),
        DeclareLaunchArgument('return_delay_s', default_value='1.0'),
        DeclareLaunchArgument('return_retry_delay_s', default_value='2.0'),
        DeclareLaunchArgument('return_max_retries', default_value='3'),
        DeclareLaunchArgument('return_tolerance_m', default_value='0.30'),
        DeclareLaunchArgument('movement_epsilon_m', default_value='0.02'),
        DeclareLaunchArgument('stationary_timeout_seconds', default_value='60.0'),
        DeclareLaunchArgument('activity_sample_period_s', default_value='1.0'),
        DeclareLaunchArgument('fail_on_robot_stall', default_value='true'),
        DeclareLaunchArgument('summary_delay_s', default_value='2.0'),
        DeclareLaunchArgument('territory_update_period', default_value='3.0'),
        DeclareLaunchArgument('selection_period', default_value='2.0'),
        DeclareLaunchArgument('failure_cooldown_s', default_value='300.0'),
        DeclareLaunchArgument('local_goal_frames_only', default_value='true'),
        DeclareLaunchArgument('allow_remote_frontier_fallback', default_value='true'),
        DeclareLaunchArgument('free_space_filter_enabled', default_value='true'),
        DeclareLaunchArgument('free_space_radius_cells', default_value='10'),
        DeclareLaunchArgument('frontier_validation_period_s', default_value='0.25'),
        DeclareLaunchArgument('min_goal_distance_m', default_value='0.50'),
        DeclareLaunchArgument('require_team_ready', default_value='true'),
        DeclareLaunchArgument('enable_territory_visualizer', default_value='true'),
        DeclareLaunchArgument('territory_viz_period', default_value='0.75'),
        OpaqueFunction(function=launch_setup),
    ])
