import ast
from pathlib import Path


def test_multi_robot_launch_enables_global_tf_bridge():
    package_dir = Path(__file__).parents[1]
    launch_source = (
        package_dir / 'launch' / 'multi_robots_complete.launch.py'
    ).read_text(encoding='utf-8')
    broadcaster_source = (
        package_dir / 'multi_robot' / 'map_tf_broadcaster.py'
    ).read_text(encoding='utf-8')

    ast.parse(launch_source)
    ast.parse(broadcaster_source)
    assert "'bridge_robot_base_tf': bridge_robot_base_tf" in launch_source
    assert "default_value='true'" in launch_source
    assert "DeclareLaunchArgument(\n            'robot_start_stagger'" in launch_source
    assert 'index * robot_start_stagger' in launch_source
    assert "default_value='10.0'" in launch_source
    assert "'shared_start_delay'" in launch_source
    assert 'max(0, len(robot_list) - 1) * robot_start_stagger' in launch_source
    assert 'self._dynamic_broadcaster.sendTransform(msg.transforms)' in broadcaster_source
    assert 'self._static_transforms[key] = transform' in broadcaster_source
    assert 'list(self._static_transforms.values())' in broadcaster_source


def test_nav2_startup_uses_extended_bond_timeout():
    package_dir = Path(__file__).parents[1]
    launch_source = (
        package_dir / 'launch' / 'navigation_launch.py'
    ).read_text(encoding='utf-8')
    robot_launch_source = (
        package_dir / 'launch' / 'multi_robot_complete.launch.py'
    ).read_text(encoding='utf-8')
    assert "'bond_timeout', default_value='15.0'" in launch_source
    assert "{'bond_timeout': bond_timeout}" in launch_source
    assert launch_source.count('namespace=namespace') >= 8
    assert "executable='component_container_isolated'" in launch_source
    assert 'parameters=[configured_params' in launch_source
    assert "'use_composition': nav2_use_composition" in robot_launch_source
    assert (
        "DeclareLaunchArgument(\n"
        "            'nav2_use_composition', default_value='false'"
    ) in robot_launch_source
