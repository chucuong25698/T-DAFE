import ast
from pathlib import Path


def test_evaluation_launch_passes_summary_metadata():
    source = (
        Path(__file__).parents[1] / 'launch' / 'evaluation.launch.py'
    ).read_text(encoding='utf-8')
    ast.parse(source)
    assert "'failure_cooldown_s': LaunchConfiguration('failure_cooldown_s')" in source
    assert "'local_goal_frames_only': LaunchConfiguration('local_goal_frames_only')" in source
    assert "'allow_remote_frontier_fallback': LaunchConfiguration(" in source
    assert "'free_space_filter_enabled': LaunchConfiguration(" in source
    assert "'free_space_radius_cells': LaunchConfiguration(" in source
    assert "'min_goal_distance_m': LaunchConfiguration('min_goal_distance_m')" in source
    assert "executable='robot_activity_monitor_node'" in source
    assert "'allocator_start_timeout_seconds'" in source
    assert "'continue_on_partial_allocator_start'" in source
    assert "'return_timeout_seconds'" in source
    assert "'require_team_ready': LaunchConfiguration('require_team_ready')" in source
    assert "'allow_remote_frontier_fallback': LaunchConfiguration(" in source


def test_robot_launch_remaps_selector_tf_topics():
    source = (
        Path(__file__).parents[2] / 'fl_dag' / 'launch' / 'fl_dag_robot.launch.py'
    ).read_text(encoding='utf-8')
    ast.parse(source)
    assert "remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]" in source
    assert "executable='mission_coordinator_node'" in source
    assert "DeclareLaunchArgument('frontier_intake_start_delay'" in source
    assert "'startup_delay_s': LaunchConfiguration(" in source
    assert "executable='frontier_free_space_validator_node'" in source
    assert "'free_space_radius_cells': LaunchConfiguration(" in source
    assert "'require_team_ready': LaunchConfiguration('require_team_ready')" in source
