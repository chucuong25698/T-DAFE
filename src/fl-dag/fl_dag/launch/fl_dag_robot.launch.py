from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    robot_id = LaunchConfiguration('robot_id')
    run_id = LaunchConfiguration('run_id')
    attempt_id = LaunchConfiguration('attempt_id')
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_frame = LaunchConfiguration('map_frame')
    base_frame = LaunchConfiguration('base_frame')
    common = {
        'robot_id': robot_id,
        'run_id': run_id,
        'attempt_id': attempt_id,
        'use_sim_time': use_sim_time,
    }
    return LaunchDescription([
        DeclareLaunchArgument('robot_id', default_value='tb1'),
        DeclareLaunchArgument('run_id', default_value='debug_run'),
        DeclareLaunchArgument('attempt_id', default_value='attempt_001'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map_frame', default_value='tb1/map'),
        DeclareLaunchArgument('base_frame', default_value='tb1/base_footprint'),
        DeclareLaunchArgument('robots', default_value='tb1,tb2,tb3'),
        DeclareLaunchArgument('block_period', default_value='1.0'),
        DeclareLaunchArgument('max_events_per_block', default_value='10'),
        DeclareLaunchArgument('parent_head_limit', default_value='8'),
        DeclareLaunchArgument('max_retries', default_value='3'),
        DeclareLaunchArgument('region_sigma', default_value='2.0'),
        DeclareLaunchArgument('transport_mode', default_value='dag'),
        DeclareLaunchArgument('allow_orphan_events', default_value='false'),
        DeclareLaunchArgument('enable_recovery', default_value='true'),
        DeclareLaunchArgument('enable_basic_selector', default_value='true'),
        DeclareLaunchArgument('enable_cresr_selector', default_value='false'),
        DeclareLaunchArgument('enable_decision_selector', default_value='false'),
        DeclareLaunchArgument('enable_territory_memory', default_value='false'),
        DeclareLaunchArgument('territory_update_period', default_value='3.0'),
        DeclareLaunchArgument('selection_period', default_value='2.0'),
        DeclareLaunchArgument('frontier_intake_start_delay', default_value='3.0'),
        DeclareLaunchArgument('frontier_validation_period_s', default_value='0.25'),
        DeclareLaunchArgument('free_space_filter_enabled', default_value='true'),
        DeclareLaunchArgument('free_space_radius_cells', default_value='10'),
        DeclareLaunchArgument('failure_cooldown_s', default_value='300.0'),
        DeclareLaunchArgument('local_goal_frames_only', default_value='true'),
        DeclareLaunchArgument('allow_remote_frontier_fallback', default_value='true'),
        DeclareLaunchArgument('min_goal_distance_m', default_value='0.50'),
        DeclareLaunchArgument('cross_rank_radius_m', default_value='0.50'),
        DeclareLaunchArgument('require_team_ready', default_value='false'),
        DeclareLaunchArgument('return_delay_s', default_value='1.0'),
        DeclareLaunchArgument('return_retry_delay_s', default_value='2.0'),
        DeclareLaunchArgument('return_max_retries', default_value='3'),
        DeclareLaunchArgument('return_tolerance_m', default_value='0.30'),
        DeclareLaunchArgument('w_lifecycle', default_value='1.0'),
        DeclareLaunchArgument('w_assignment', default_value='2.0'),
        DeclareLaunchArgument('w_missing', default_value='1.0'),
        DeclareLaunchArgument('w_stale', default_value='1.0'),
        DeclareLaunchArgument('w_failure', default_value='1.0'),
        DeclareLaunchArgument('w_region', default_value='1.0'),
        DeclareLaunchArgument('w_heading', default_value='0.5'),
        Node(
            package='fl_dag', executable='frontier_intake_node',
            namespace=robot_id, name='frontier_intake', output='screen',
            parameters=[common, {
                'startup_delay_s': LaunchConfiguration(
                    'frontier_intake_start_delay'
                ),
                'free_space_filter_enabled': LaunchConfiguration(
                    'free_space_filter_enabled'
                ),
                'free_space_radius_cells': LaunchConfiguration(
                    'free_space_radius_cells'
                ),
            }],
        ),
        Node(
            package='fl_dag', executable='frontier_lifecycle_node',
            namespace=robot_id, name='frontier_lifecycle', output='screen',
            parameters=[common, {
                'free_space_filter_enabled': LaunchConfiguration(
                    'free_space_filter_enabled'
                ),
                'free_space_radius_cells': LaunchConfiguration(
                    'free_space_radius_cells'
                ),
            }],
        ),
        Node(
            package='fl_dag', executable='frontier_free_space_validator_node',
            namespace=robot_id, name='frontier_free_space_validator',
            output='screen',
            parameters=[common, {
                'validation_period_s': LaunchConfiguration(
                    'frontier_validation_period_s'
                ),
                'free_space_filter_enabled': LaunchConfiguration(
                    'free_space_filter_enabled'
                ),
                'free_space_radius_cells': LaunchConfiguration(
                    'free_space_radius_cells'
                ),
            }],
        ),
        Node(
            package='fl_dag', executable='dag_store_node',
            namespace=robot_id, name='dag_store', output='screen',
            parameters=[common],
        ),
        Node(
            package='fl_dag', executable='dag_block_builder_node',
            namespace=robot_id, name='dag_block_builder', output='screen',
            parameters=[common, {
                'block_period': LaunchConfiguration('block_period'),
                'max_events_per_block': LaunchConfiguration('max_events_per_block'),
                'parent_head_limit': LaunchConfiguration('parent_head_limit'),
            }],
        ),
        Node(
            package='fl_dag', executable='dag_sync_node',
            namespace=robot_id, name='dag_sync', output='screen',
            parameters=[common, {
                'robots': LaunchConfiguration('robots'),
                'transport_mode': LaunchConfiguration('transport_mode'),
            }],
        ),
        Node(
            package='fl_dag', executable='missing_block_recovery_node',
            namespace=robot_id, name='missing_block_recovery', output='screen',
            parameters=[common, {'max_retries': LaunchConfiguration('max_retries')}],
            condition=IfCondition(LaunchConfiguration('enable_recovery')),
        ),
        Node(
            package='fl_dag', executable='dag_event_replay_node',
            namespace=robot_id, name='dag_event_replay', output='screen',
            parameters=[common],
        ),
        Node(
            package='fl_dag', executable='frontier_state_inference_node',
            namespace=robot_id, name='frontier_state_inference', output='screen',
            parameters=[common, {
                'allow_orphan_events': LaunchConfiguration('allow_orphan_events'),
            }],
        ),
        Node(
            package='fl_dag', executable='frontier_selector_node',
            namespace=robot_id, name='frontier_selector', output='screen',
            parameters=[common, {
                'map_frame': map_frame,
                'base_frame': base_frame,
                'selection_period': LaunchConfiguration('selection_period'),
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
                'min_goal_distance_m': LaunchConfiguration('min_goal_distance_m'),
                'require_team_ready': LaunchConfiguration('require_team_ready'),
            }],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
            condition=IfCondition(LaunchConfiguration('enable_basic_selector')),
        ),
        Node(
            package='fl_dag', executable='cresr_selector_node',
            namespace=robot_id, name='cresr_selector', output='screen',
            parameters=[common, {
                'map_frame': map_frame,
                'base_frame': base_frame,
                'selection_period': LaunchConfiguration('selection_period'),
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
                'min_goal_distance_m': LaunchConfiguration('min_goal_distance_m'),
                'require_team_ready': LaunchConfiguration('require_team_ready'),
                'cross_rank_radius_m': LaunchConfiguration('cross_rank_radius_m'),
            }],
            condition=IfCondition(LaunchConfiguration('enable_cresr_selector')),
        ),
        Node(
            package='fl_dag', executable='completion_region_estimator_node',
            namespace=robot_id, name='completion_region_estimator', output='screen',
            parameters=[common, {
                'robots': LaunchConfiguration('robots'),
                'map_frame': 'map',
                'territory_update_period': LaunchConfiguration('territory_update_period'),
                'region_sigma': LaunchConfiguration('region_sigma'),
            }],
            condition=IfCondition(LaunchConfiguration('enable_territory_memory')),
        ),
        Node(
            package='fl_dag', executable='growth_direction_estimator_node',
            namespace=robot_id, name='growth_direction_estimator', output='screen',
            parameters=[common, {
                'robots': LaunchConfiguration('robots'),
                'map_frame': 'map',
                'territory_update_period': LaunchConfiguration('territory_update_period'),
                'region_sigma': LaunchConfiguration('region_sigma'),
            }],
            condition=IfCondition(LaunchConfiguration('enable_territory_memory')),
        ),
        Node(
            package='fl_dag', executable='territory_aware_selector_node',
            namespace=robot_id, name='territory_aware_selector', output='screen',
            parameters=[common, {
                'robots': LaunchConfiguration('robots'),
                'map_frame': map_frame,
                'base_frame': base_frame,
                'selection_period': LaunchConfiguration('selection_period'),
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
                'min_goal_distance_m': LaunchConfiguration('min_goal_distance_m'),
                'require_team_ready': LaunchConfiguration('require_team_ready'),
                'w_lifecycle': LaunchConfiguration('w_lifecycle'),
                'w_assignment': LaunchConfiguration('w_assignment'),
                'w_missing': LaunchConfiguration('w_missing'),
                'w_stale': LaunchConfiguration('w_stale'),
                'w_failure': LaunchConfiguration('w_failure'),
                'w_region': LaunchConfiguration('w_region'),
                'w_heading': LaunchConfiguration('w_heading'),
            }],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
            condition=IfCondition(LaunchConfiguration('enable_decision_selector')),
        ),
        Node(
            package='fl_dag', executable='dag_viewer_node',
            namespace=robot_id, name='dag_viewer', output='screen',
            parameters=[common],
        ),
        Node(
            package='fl_dag', executable='mission_coordinator_node',
            namespace=robot_id, name='mission_coordinator', output='screen',
            parameters=[common, {
                'robots': LaunchConfiguration('robots'),
                'map_frame': map_frame,
                'base_frame': base_frame,
                'return_delay_s': LaunchConfiguration('return_delay_s'),
                'return_retry_delay_s': LaunchConfiguration('return_retry_delay_s'),
                'return_max_retries': LaunchConfiguration('return_max_retries'),
                'return_tolerance_m': LaunchConfiguration('return_tolerance_m'),
            }],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
        ),
    ])
