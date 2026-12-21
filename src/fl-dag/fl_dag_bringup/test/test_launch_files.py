import ast
from pathlib import Path


def test_launch_files_are_valid_python_and_do_not_record_rosbags():
    launch_dir = Path(__file__).parents[1] / 'launch'
    for filename in ('experiment.launch.py', 'full_experiment.launch.py'):
        source = (launch_dir / filename).read_text(encoding='utf-8')
        ast.parse(source)
        assert 'ros2 bag record' not in source


def test_manual_full_experiment_enables_visualization_support():
    package_dir = Path(__file__).parents[1]
    launch_source = (
        package_dir / 'launch' / 'full_experiment.launch.py'
    ).read_text(encoding='utf-8')
    runner_source = (
        package_dir / 'fl_dag_bringup' / 'benchmark_runner.py'
    ).read_text(encoding='utf-8')

    assert "DeclareLaunchArgument('enable_map_merge', default_value='true')" in launch_source
    assert "DeclareLaunchArgument('bridge_robot_base_tf', default_value='true')" in launch_source
    assert "DeclareLaunchArgument('robot_start_stagger', default_value='10.0')" in launch_source
    assert "DeclareLaunchArgument('experiment_start_delay', default_value='auto')" in launch_source
    assert "DeclareLaunchArgument('nav2_bond_timeout', default_value='15.0')" in launch_source
    assert 'max(0, len(robots) - 1) * robot_start_stagger' in launch_source
    assert "DeclareLaunchArgument('require_team_ready', default_value='true')" in launch_source
    assert (
        "DeclareLaunchArgument('allow_remote_frontier_fallback', "
        "default_value='true')" in launch_source
    )
    assert (
        "DeclareLaunchArgument('free_space_radius_cells', "
        "default_value='3')" in launch_source
    )
    assert "'free_space_filter_enabled': LaunchConfiguration(" in launch_source
    assert "'continue_on_partial_allocator_start'" in launch_source
    assert "DeclareLaunchArgument('physics_update_rate', default_value='1000')" in launch_source
    assert "'enable_map_merge:=false'" in runner_source
    assert "'bridge_robot_base_tf:=false'" in runner_source
