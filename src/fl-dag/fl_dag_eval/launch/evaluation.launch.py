from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    common = {
        'run_id': LaunchConfiguration('run_id'),
        'output_dir': LaunchConfiguration('output_dir'),
        'robots': LaunchConfiguration('robots'),
        'use_sim_time': LaunchConfiguration('use_sim_time'),
    }
    return LaunchDescription([
        DeclareLaunchArgument('run_id', default_value='debug_run'),
        DeclareLaunchArgument('attempt_id', default_value='attempt_001'),
        DeclareLaunchArgument('output_dir', default_value='results'),
        DeclareLaunchArgument('robots', default_value='tb1,tb2,tb3'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('seed', default_value='0'),
        DeclareLaunchArgument('map_id', default_value='unknown'),
        DeclareLaunchArgument('baseline_id', default_value='B4'),
        DeclareLaunchArgument('network_profile', default_value='custom'),
        DeclareLaunchArgument('block_period', default_value='1.0'),
        DeclareLaunchArgument('max_events_per_block', default_value='10'),
        DeclareLaunchArgument('parent_head_limit', default_value='8'),
        DeclareLaunchArgument('max_retries', default_value='3'),
        DeclareLaunchArgument('match_radius', default_value='0.50'),
        DeclareLaunchArgument('region_sigma', default_value='2.0'),
        DeclareLaunchArgument('loss_rate', default_value='0.0'),
        DeclareLaunchArgument('delay_ms', default_value='0.0'),
        DeclareLaunchArgument('jitter_ms', default_value='0.0'),
        DeclareLaunchArgument('blackout_windows', default_value=''),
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
        DeclareLaunchArgument('movement_epsilon_m', default_value='0.02'),
        DeclareLaunchArgument('stationary_timeout_seconds', default_value='60.0'),
        DeclareLaunchArgument('activity_sample_period_s', default_value='1.0'),
        DeclareLaunchArgument('fail_on_robot_stall', default_value='true'),
        DeclareLaunchArgument('return_delay_s', default_value='1.0'),
        DeclareLaunchArgument('return_retry_delay_s', default_value='2.0'),
        DeclareLaunchArgument('return_max_retries', default_value='3'),
        DeclareLaunchArgument('return_tolerance_m', default_value='0.30'),
        DeclareLaunchArgument('summary_delay_s', default_value='2.0'),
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
        Node(
            package='fl_dag_eval', executable='run_manifest_node',
            name='run_manifest', output='screen', parameters=[common, {
                'attempt_id': LaunchConfiguration('attempt_id'),
                'seed': LaunchConfiguration('seed'),
                'map_id': LaunchConfiguration('map_id'),
                'baseline_id': LaunchConfiguration('baseline_id'),
                'network_profile': LaunchConfiguration('network_profile'),
                'block_period': LaunchConfiguration('block_period'),
                'max_events_per_block': LaunchConfiguration('max_events_per_block'),
                'parent_head_limit': LaunchConfiguration('parent_head_limit'),
                'max_retries': LaunchConfiguration('max_retries'),
                'match_radius': LaunchConfiguration('match_radius'),
                'region_sigma': LaunchConfiguration('region_sigma'),
                'coverage_threshold': LaunchConfiguration('coverage_threshold'),
                'stop_on_no_frontiers': LaunchConfiguration('stop_on_no_frontiers'),
                'no_frontier_hold_time': LaunchConfiguration('no_frontier_hold_time'),
                'timeout_seconds': LaunchConfiguration('timeout_seconds'),
                'success_requires_coverage': LaunchConfiguration('success_requires_coverage'),
                'reconnect_settle_time': LaunchConfiguration('reconnect_settle_time'),
                'failure_cooldown_s': LaunchConfiguration('failure_cooldown_s'),
                'local_goal_frames_only': LaunchConfiguration('local_goal_frames_only'),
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
                'min_goal_distance_m': LaunchConfiguration('min_goal_distance_m'),
                'require_team_ready': LaunchConfiguration('require_team_ready'),
                'allocator_start_timeout_seconds': LaunchConfiguration(
                    'allocator_start_timeout_seconds'
                ),
                'continue_on_partial_allocator_start': LaunchConfiguration(
                    'continue_on_partial_allocator_start'
                ),
                'wait_for_return': LaunchConfiguration('wait_for_return'),
                'return_timeout_seconds': LaunchConfiguration('return_timeout_seconds'),
                'movement_epsilon_m': LaunchConfiguration('movement_epsilon_m'),
                'stationary_timeout_seconds': LaunchConfiguration(
                    'stationary_timeout_seconds'
                ),
                'fail_on_robot_stall': LaunchConfiguration('fail_on_robot_stall'),
                'activity_sample_period_s': LaunchConfiguration(
                    'activity_sample_period_s'
                ),
                'return_delay_s': LaunchConfiguration('return_delay_s'),
                'return_retry_delay_s': LaunchConfiguration('return_retry_delay_s'),
                'return_max_retries': LaunchConfiguration('return_max_retries'),
                'return_tolerance_m': LaunchConfiguration('return_tolerance_m'),
            }],
        ),
        Node(
            package='fl_dag_eval', executable='network_impairment_relay_node',
            name='network_impairment_relay', output='screen',
            parameters=[common, {
                'seed': LaunchConfiguration('seed'),
                'loss_rate': LaunchConfiguration('loss_rate'),
                'delay_ms': LaunchConfiguration('delay_ms'),
                'jitter_ms': LaunchConfiguration('jitter_ms'),
                'blackout_windows': LaunchConfiguration('blackout_windows'),
            }],
        ),
        Node(package='fl_dag_eval', executable='ground_truth_registry_node',
             name='ground_truth_registry', parameters=[common]),
        Node(package='fl_dag_eval', executable='block_metrics_node',
             name='block_metrics', parameters=[common]),
        Node(package='fl_dag_eval', executable='frontier_matcher_node',
             name='frontier_matcher', parameters=[common, {
                 'match_radius': LaunchConfiguration('match_radius'),
             }]),
        Node(package='fl_dag_eval', executable='synchronization_evaluator_node',
             name='synchronization_evaluator', parameters=[common]),
        Node(package='fl_dag_eval', executable='coordination_metrics_node',
             name='coordination_metrics', parameters=[common]),
        Node(package='fl_dag_eval', executable='causal_trace_recorder_node',
             name='causal_trace_recorder', parameters=[common, {
                 'attempt_id': LaunchConfiguration('attempt_id'),
             }]),
        Node(package='fl_dag_eval', executable='territory_metrics_node',
             name='territory_metrics', parameters=[common]),
        Node(package='fl_dag_eval', executable='assignment_consistency_monitor_node',
             name='assignment_consistency_monitor', parameters=[common]),
        Node(package='fl_dag_eval', executable='coverage_bandwidth_node',
             name='coverage_bandwidth', parameters=[common, {
                 'map_id': LaunchConfiguration('map_id'),
             }]),
        Node(package='fl_dag_eval', executable='resource_monitor_node',
             name='resource_monitor', parameters=[common]),
        Node(package='fl_dag_eval', executable='robot_activity_monitor_node',
             name='robot_activity_monitor', parameters=[common, {
                 'movement_epsilon_m': LaunchConfiguration('movement_epsilon_m'),
                 'stationary_timeout_seconds': LaunchConfiguration(
                     'stationary_timeout_seconds'
                 ),
                 'activity_sample_period_s': LaunchConfiguration(
                     'activity_sample_period_s'
                 ),
             }]),
        Node(package='fl_dag_eval', executable='experiment_supervisor_node',
             name='experiment_supervisor', parameters=[common, {
                 'timeout_seconds': LaunchConfiguration('timeout_seconds'),
                 'network_profile': LaunchConfiguration('network_profile'),
                 'blackout_windows': LaunchConfiguration('blackout_windows'),
                 'coverage_threshold': LaunchConfiguration('coverage_threshold'),
                 'stop_on_no_frontiers': LaunchConfiguration('stop_on_no_frontiers'),
                 'no_frontier_hold_time': LaunchConfiguration('no_frontier_hold_time'),
                 'startup_grace_seconds': LaunchConfiguration('startup_grace_seconds'),
                 'success_requires_coverage': LaunchConfiguration('success_requires_coverage'),
                 'reconnect_settle_time': LaunchConfiguration('reconnect_settle_time'),
                 'allocator_start_timeout_seconds': LaunchConfiguration(
                     'allocator_start_timeout_seconds'
                 ),
                 'continue_on_partial_allocator_start': LaunchConfiguration(
                     'continue_on_partial_allocator_start'
                 ),
                 'wait_for_return': LaunchConfiguration('wait_for_return'),
                 'return_timeout_seconds': LaunchConfiguration('return_timeout_seconds'),
                 'fail_on_robot_stall': LaunchConfiguration('fail_on_robot_stall'),
             }]),
        Node(package='fl_dag_eval', executable='result_summary_node',
             name='result_summary', parameters=[common, {
                 'summary_delay_s': LaunchConfiguration('summary_delay_s'),
                 'failure_cooldown_s': LaunchConfiguration('failure_cooldown_s'),
                 'local_goal_frames_only': LaunchConfiguration('local_goal_frames_only'),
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
                 'min_goal_distance_m': LaunchConfiguration('min_goal_distance_m'),
             }]),
        Node(
            package='fl_dag_eval', executable='territory_visualizer_node',
            name='territory_visualizer', parameters=[common, {
                'territory_viz_period': LaunchConfiguration('territory_viz_period'),
            }],
            condition=IfCondition(LaunchConfiguration('enable_territory_visualizer')),
        ),
    ])
