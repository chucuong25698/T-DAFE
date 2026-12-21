import json
import os
import subprocess
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String

from .common import STATE_QOS


class RunManifestNode(Node):
    def __init__(self) -> None:
        super().__init__('run_manifest')
        defaults = {
            'run_id': 'debug_run', 'output_dir': 'results', 'map_id': 'unknown',
            'baseline_id': 'B4', 'robots': 'tb1,tb2,tb3', 'seed': 0,
            'attempt_id': 'attempt_001', 'match_radius': 0.50,
            'region_sigma': 2.0,
            'network_profile': 'N0', 'qos_profile': 'relay_controlled',
            'block_period': 1.0, 'max_events_per_block': 10,
            'parent_head_limit': 8, 'max_retries': 3,
            'cache_ttl': 120.0,
            'coverage_threshold': 0.90, 'stop_on_no_frontiers': True,
            'no_frontier_hold_time': 25.0, 'timeout_seconds': 900.0,
            'success_requires_coverage': True, 'reconnect_settle_time': 45.0,
            'failure_cooldown_s': 300.0, 'local_goal_frames_only': True,
            'allow_remote_frontier_fallback': True,
            'free_space_filter_enabled': True,
            'free_space_radius_cells': 10,
            'frontier_validation_period_s': 0.25,
            'min_goal_distance_m': 0.50, 'require_team_ready': True,
            'allocator_start_timeout_seconds': 120.0, 'wait_for_return': True,
            'continue_on_partial_allocator_start': True,
            'return_timeout_seconds': 180.0, 'movement_epsilon_m': 0.02,
            'stationary_timeout_seconds': 60.0, 'fail_on_robot_stall': True,
            'activity_sample_period_s': 1.0, 'return_delay_s': 1.0,
            'return_retry_delay_s': 2.0, 'return_max_retries': 3,
            'return_tolerance_m': 0.30,
        }
        dynamic = ParameterDescriptor(dynamic_typing=True)
        for name, value in defaults.items():
            self.declare_parameter(name, value, dynamic)
        self._publisher = self.create_publisher(
            String, '/evaluation/run_state', STATE_QOS
        )
        self._write_manifest()

    def _write_manifest(self) -> None:
        values = {name: self.get_parameter(name).value for name in [
            'run_id', 'map_id', 'baseline_id', 'robots', 'seed',
            'attempt_id', 'match_radius', 'region_sigma',
            'network_profile', 'qos_profile', 'block_period',
            'max_events_per_block', 'parent_head_limit', 'max_retries', 'cache_ttl',
            'coverage_threshold', 'stop_on_no_frontiers', 'no_frontier_hold_time',
            'timeout_seconds', 'success_requires_coverage', 'reconnect_settle_time',
            'failure_cooldown_s', 'local_goal_frames_only', 'min_goal_distance_m',
            'allow_remote_frontier_fallback',
            'free_space_filter_enabled', 'free_space_radius_cells',
            'frontier_validation_period_s',
            'require_team_ready',
            'allocator_start_timeout_seconds',
            'continue_on_partial_allocator_start', 'wait_for_return',
            'return_timeout_seconds', 'movement_epsilon_m',
            'stationary_timeout_seconds', 'fail_on_robot_stall',
            'activity_sample_period_s', 'return_delay_s',
            'return_retry_delay_s', 'return_max_retries', 'return_tolerance_m',
        ]}
        values['data_schema_version'] = 8
        values['code_snapshot_sha256'] = os.environ.get(
            'T_DAFE_CODE_SNAPSHOT_SHA256', ''
        )
        values['ros_domain_id'] = os.environ.get('ROS_DOMAIN_ID', '')
        values['rmw_implementation'] = os.environ.get('RMW_IMPLEMENTATION', '')
        values['gazebo_master_uri'] = os.environ.get(
            'T_DAFE_GAZEBO_MASTER_URI', os.environ.get('GAZEBO_MASTER_URI', '')
        )
        values['physics_update_rate'] = os.environ.get(
            'T_DAFE_PHYSICS_UPDATE_RATE', ''
        )
        values['team_size'] = len([item for item in str(values['robots']).split(',') if item])
        values['ros_distro'] = os.environ.get('ROS_DISTRO', '')
        try:
            values['git_commit'] = subprocess.check_output(
                ['git', 'rev-parse', 'HEAD'], text=True, stderr=subprocess.DEVNULL,
            ).strip()
            values['dirty_worktree'] = bool(subprocess.check_output(
                ['git', 'status', '--porcelain'], text=True,
                stderr=subprocess.DEVNULL,
            ).strip())
        except (OSError, subprocess.SubprocessError):
            values['git_commit'] = 'unknown'
            values['dirty_worktree'] = True
        run_dir = Path(str(self.get_parameter('output_dir').value)) / str(values['run_id'])
        run_dir.mkdir(parents=True, exist_ok=True)
        target = run_dir / 'run_config.yaml'
        temp = target.with_suffix('.yaml.tmp')
        temp.write_text(json.dumps(values, indent=2, sort_keys=True), encoding='utf-8')
        temp.replace(target)
        msg = String()
        msg.data = json.dumps({'state': 'MANIFEST_READY', 'run_id': values['run_id']})
        self._publisher.publish(msg)
        self.get_logger().info(f'Wrote run manifest: {target}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RunManifestNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as exc:
        if rclpy.ok() or 'Unable to convert call argument' not in str(exc):
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
