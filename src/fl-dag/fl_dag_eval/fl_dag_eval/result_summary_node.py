import csv
import json
import os
import time
from pathlib import Path

from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from .common import run_directory
from .csv_writer import CsvWriter


SUMMARY_FIELDS = [
    'run_id', 'attempt_id', 'data_schema_version', 'map_id', 'robot_count', 'seed',
    'baseline_id', 'network_profile', 'match_radius', 'region_sigma',
    'failure_cooldown_s', 'local_goal_frames_only',
    'allow_remote_frontier_fallback', 'free_space_filter_enabled',
    'free_space_radius_cells', 'frontier_validation_period_s',
    'min_goal_distance_m',
    'success', 'exploration_success', 'return_success', 'stop_reason',
    'return_stop_reason', 'complete_time', 'completion_time_s', 'return_duration_s',
    'total_duration_s', 'duration',
    'first_frontier_event_time', 'first_selector_decision_time',
    'first_nav_goal_time', 'first_nav_success_time', 'first_nav_failure_time',
    'first_motion_time', 'mean_first_motion_time_s',
    'frontier_to_first_selector_delay_s', 'selector_to_first_motion_delay_s',
    'selector_to_first_nav_success_delay_s', 'coverage_10_time_s',
    'coverage_25_time_s', 'coverage_50_time_s', 'coverage_75_time_s',
    'coverage_90_time_s', 'frontier_events', 'blocks', 'network_decisions',
    'transmitted_blocks', 'transmitted_events', 'block_metric_rows',
    'frontier_state_rows', 'graph_summary_rows', 'sync_mpdr', 'sync_mpdl_mean',
    'sync_rbr', 'sync_recovery_latency_mean', 'sync_fsdr',
    'sync_comparable_states', 'sync_disagree_states', 'sync_fsdr_defined',
    'selector_decisions', 'duplicate_count', 'stale_corrections',
    'recovery_corrections', 'wasted_travel_distance', 'navigation_failures',
    'navigation_failure_rate', 'assignment_conflict_duration_s',
    'explored_area_ratio', 'coverage_mode',
    'team_distance', 'coverage_efficiency',
    'total_dag_bytes', 'total_recovery_bytes', 'total_pose_bytes', 'total_map_bytes',
    'bytes_per_frontier_event', 'recovery_overhead_ratio',
    'bandwidth_per_robot', 'dag_to_map_ratio', 'territory_rows',
    'territory_overlap_ratio', 'frontier_other_territory_rate',
    'growth_direction_separation', 'mean_region_influence',
    'mean_heading_conflict', 'assignment_rows', 'assignment_conflicts',
    'assignment_consistency_rate', 'nav_success_count',
    'nav_goal_duration_success_mean_s', 'nav_goal_duration_success_p50_s',
    'nav_goal_duration_success_max_s', 'nav_goal_duration_failure_mean_s',
    'nav_goal_duration_failure_p50_s', 'nav_goal_duration_failure_max_s',
    'active_frontier_robot_count_end', 'robots_with_motion_count',
    'resource_rows', 'cpu_avg_percent', 'cpu_peak_percent', 'rss_avg_mb',
    'rss_peak_mb', 'robot_activity_rows', 'stalled_robot_count',
    'stall_event_count', 'team_exploration_distance_m',
    'team_return_distance_m', 'team_activity_distance_m',
]

ROBOT_STATISTICS_FIELDS = [
    'run_id', 'robot_id', 'final_phase', 'distance_exploration_m',
    'distance_return_m', 'distance_total_m', 'moving_time_s',
    'stationary_time_s', 'max_stationary_duration_s', 'average_speed_mps',
    'distance_to_start_m', 'stall_event_count', 'detail',
]


def _load_json(path: Path) -> dict:
    if not path.exists():
        return {}
    try:
        return json.loads(path.read_text(encoding='utf-8'))
    except json.JSONDecodeError:
        return {}


def _read_rows(path: Path):
    if not path.exists() or path.stat().st_size == 0:
        return []
    with path.open(newline='', encoding='utf-8') as handle:
        return list(csv.DictReader(handle))


def _float(row: dict, key: str, default: float = 0.0) -> float:
    try:
        return float(row.get(key, default) or default)
    except (TypeError, ValueError):
        return default


def _bool_value(value) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    return str(value).strip().lower() in {'1', 'true', 'yes', 'on'}


def _int(row: dict, key: str, default: int = 0) -> int:
    try:
        return int(float(row.get(key, default) or default))
    except (TypeError, ValueError):
        return default


def _percentile(values: list[float], percentile: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    index = int(round((len(ordered) - 1) * percentile))
    return ordered[max(0, min(index, len(ordered) - 1))]


def _min_time(values: list[float]) -> float | None:
    finite = [value for value in values if value >= 0.0]
    return min(finite) if finite else None


def _value_or_zero(value: float | None) -> float:
    return value if value is not None else 0.0


def _delay(start: float | None, end: float | None) -> float:
    return end - start if start is not None and end is not None else 0.0


class ResultSummaryNode(Node):
    def __init__(self) -> None:
        super().__init__('result_summary')
        self.declare_parameter('run_id', 'debug_run')
        self.declare_parameter('output_dir', 'results')
        dynamic_double = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter('summary_delay_s', 2.0, dynamic_double)
        self._run_id = str(self.get_parameter('run_id').value)
        self._output_dir = Path(str(self.get_parameter('output_dir').value))
        self._summary_delay_s = float(self.get_parameter('summary_delay_s').value)
        self._run_dir = run_directory(self._output_dir, self._run_id)
        self._done = False
        self._summary_due_at = None
        self.create_subscription(String, '/evaluation/run_state', self._on_run_state, 20)
        self.create_timer(0.25, self._maybe_write_pending_summary)

    def _on_run_state(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if payload.get('state') == 'FINISHED' and self._summary_due_at is None:
            self._summary_due_at = time.monotonic() + max(0.0, self._summary_delay_s)

    def _maybe_write_pending_summary(self) -> None:
        if self._summary_due_at is None or self._done:
            return
        if time.monotonic() >= self._summary_due_at:
            self.write_summary()

    def _last_row(self, filename: str) -> dict:
        rows = _read_rows(self._run_dir / filename)
        return rows[-1] if rows else {}

    def _count_rows(self, filename: str) -> int:
        return len(_read_rows(self._run_dir / filename))

    def _sum_column(self, filename: str, column: str) -> float:
        return sum(_float(row, column) for row in _read_rows(self._run_dir / filename))

    def _mean_column(self, filename: str, column: str) -> float:
        rows = _read_rows(self._run_dir / filename)
        values = [_float(row, column) for row in rows]
        return sum(values) / len(values) if values else 0.0

    def _filtered_values(self, filename: str, column: str, **equals):
        rows = _read_rows(self._run_dir / filename)
        return [
            _float(row, column) for row in rows
            if all(str(row.get(key, '')) == str(value) for key, value in equals.items())
        ]

    def _coverage_times(self, exploration_rows: list[dict]) -> dict[str, float]:
        thresholds = {
            'coverage_10_time_s': 0.10,
            'coverage_25_time_s': 0.25,
            'coverage_50_time_s': 0.50,
            'coverage_75_time_s': 0.75,
            'coverage_90_time_s': 0.90,
        }
        output = {name: 0.0 for name in thresholds}
        for row in sorted(exploration_rows, key=lambda item: _float(item, 'sim_time')):
            coverage = _float(row, 'explored_area_ratio')
            timestamp = _float(row, 'sim_time')
            for name, threshold in thresholds.items():
                if output[name] == 0.0 and coverage >= threshold:
                    output[name] = timestamp
        return output

    def _robot_statistics(self) -> list[dict]:
        latest = {}
        for row in sorted(
            _read_rows(self._run_dir / 'robot_activity.csv'),
            key=lambda item: _float(item, 'sim_time'),
        ):
            robot = row.get('robot_id', '')
            if robot:
                latest[robot] = row
        statistics = []
        for robot, row in sorted(latest.items()):
            statistics.append({
                'run_id': self._run_id,
                'robot_id': robot,
                'final_phase': row.get('phase', ''),
                'distance_exploration_m': _float(row, 'distance_exploration_m'),
                'distance_return_m': _float(row, 'distance_return_m'),
                'distance_total_m': _float(row, 'distance_total_m'),
                'moving_time_s': _float(row, 'moving_time_s'),
                'stationary_time_s': _float(row, 'stationary_time_s'),
                'max_stationary_duration_s': _float(
                    row, 'max_stationary_duration_s'
                ),
                'average_speed_mps': _float(row, 'average_speed_mps'),
                'distance_to_start_m': _float(row, 'distance_to_start_m', -1.0),
                'stall_event_count': _int(row, 'stall_event_count'),
                'detail': row.get('detail', ''),
            })
        writer = CsvWriter(
            self._run_dir / 'robot_statistics.csv', ROBOT_STATISTICS_FIELDS
        )
        for row in statistics:
            writer.write(row)
        writer.close()
        return statistics

    def _timing_metrics(
        self,
        exploration_rows: list[dict],
        navigation_rows: list[dict],
    ) -> dict[str, float]:
        frontier_rows = _read_rows(self._run_dir / 'frontier_events.csv')
        selector_rows = _read_rows(self._run_dir / 'selector_decisions.csv')
        odometry_rows = _read_rows(self._run_dir / 'odometry_metrics.csv')

        first_frontier = _min_time([
            _float(row, 'sim_time') for row in frontier_rows
        ])
        first_selector = _min_time([
            _float(row, 'sim_time') for row in selector_rows
        ])
        first_nav_goal = _min_time([
            _float(row, 'sim_time') for row in navigation_rows
            if _int(row, 'decision_type') == 0 and
            'no_nav2_goal' not in str(row.get('detail', ''))
        ])
        first_nav_success = _min_time([
            _float(row, 'sim_time') for row in navigation_rows
            if _float(row, 'navigation_success') > 0.0
        ])
        first_nav_failure = _min_time([
            _float(row, 'sim_time') for row in navigation_rows
            if _float(row, 'navigation_failure') > 0.0
        ])

        first_motion_by_robot = {}
        last_odometry_by_robot = {}
        for row in sorted(odometry_rows, key=lambda item: _float(item, 'sim_time')):
            robot = row.get('robot_id', '')
            if not robot:
                continue
            last_odometry_by_robot[robot] = row
            if robot not in first_motion_by_robot and _float(row, 'distance_total') > 0.10:
                first_motion_by_robot[robot] = _float(row, 'sim_time')
        first_motion_values = list(first_motion_by_robot.values())
        first_motion = min(first_motion_values) if first_motion_values else None

        nav_success_durations = [
            _float(row, 'goal_duration_s') for row in navigation_rows
            if _float(row, 'navigation_success') > 0.0 and
            _float(row, 'goal_duration_s') > 0.0
        ]
        nav_failure_durations = [
            _float(row, 'goal_duration_s') for row in navigation_rows
            if _float(row, 'navigation_failure') > 0.0 and
            _float(row, 'goal_duration_s') > 0.0
        ]

        output = {
            'first_frontier_event_time': _value_or_zero(first_frontier),
            'first_selector_decision_time': _value_or_zero(first_selector),
            'first_nav_goal_time': _value_or_zero(first_nav_goal),
            'first_nav_success_time': _value_or_zero(first_nav_success),
            'first_nav_failure_time': _value_or_zero(first_nav_failure),
            'first_motion_time': _value_or_zero(first_motion),
            'mean_first_motion_time_s': (
                sum(first_motion_values) / len(first_motion_values)
                if first_motion_values else 0.0
            ),
            'frontier_to_first_selector_delay_s': _delay(first_frontier, first_selector),
            'selector_to_first_motion_delay_s': _delay(first_selector, first_motion),
            'selector_to_first_nav_success_delay_s': _delay(first_selector, first_nav_success),
            'nav_goal_duration_success_mean_s': (
                sum(nav_success_durations) / len(nav_success_durations)
                if nav_success_durations else 0.0
            ),
            'nav_goal_duration_success_p50_s': _percentile(nav_success_durations, 0.50),
            'nav_goal_duration_success_max_s': max(nav_success_durations, default=0.0),
            'nav_goal_duration_failure_mean_s': (
                sum(nav_failure_durations) / len(nav_failure_durations)
                if nav_failure_durations else 0.0
            ),
            'nav_goal_duration_failure_p50_s': _percentile(nav_failure_durations, 0.50),
            'nav_goal_duration_failure_max_s': max(nav_failure_durations, default=0.0),
            'active_frontier_robot_count_end': sum(
                1 for row in last_odometry_by_robot.values()
                if str(row.get('active_frontier_id', ''))
            ),
            'robots_with_motion_count': len(first_motion_by_robot),
        }
        output.update(self._coverage_times(exploration_rows))
        return output

    def write_summary(self) -> dict:
        if self._done:
            return {}
        self._done = True
        config = _load_json(self._run_dir / 'run_config.yaml')
        result = _load_json(self._run_dir / 'run_result.yaml')
        sync_last = self._last_row('sync_summary.csv')
        exploration_rows = _read_rows(self._run_dir / 'exploration_metrics.csv')
        exploration_last = exploration_rows[-1] if exploration_rows else {}
        sync_rows = _read_rows(self._run_dir / 'sync_metrics.csv')
        navigation_rows = _read_rows(self._run_dir / 'navigation_metrics.csv')
        resource_cpu = self._filtered_values(
            'resource_metrics.csv', 'cpu_percent', scope='session_total'
        )
        resource_rss = self._filtered_values(
            'resource_metrics.csv', 'rss_mb', scope='session_total'
        )
        transmitted_events = self._count_rows('block_events.csv')
        total_dag_bytes = _float(exploration_last, 'total_dag_bytes')
        total_pose_bytes = _float(exploration_last, 'total_pose_bytes')
        recovery_bytes = _float(exploration_last, 'total_recovery_bytes')
        map_bytes = _float(exploration_last, 'total_map_bytes')
        duration = _float(result, 'completion_time_s', _float(result, 'duration'))
        robot_count = int(config.get('team_size', 0) or 0)
        nav_successes = sum(_float(row, 'navigation_success') for row in navigation_rows)
        nav_failures = sum(_float(row, 'navigation_failure') for row in navigation_rows)
        timing_metrics = self._timing_metrics(exploration_rows, navigation_rows)
        robot_statistics = self._robot_statistics()
        comparable_assignments = self._sum_column(
            'assignment_consistency.csv', 'comparable_snapshot'
        )
        consistent_assignments = sum(
            _float(row, 'consistent') for row in _read_rows(
                self._run_dir / 'assignment_consistency.csv'
            ) if _float(row, 'comparable_snapshot') > 0.0
        )
        row = {
            'run_id': self._run_id,
            'data_schema_version': config.get('data_schema_version', 0),
            'attempt_id': config.get('attempt_id', ''),
            'match_radius': config.get('match_radius', 0.5),
            'region_sigma': config.get('region_sigma', 2.0),
            'map_id': config.get('map_id', ''),
            'robot_count': robot_count,
            'seed': config.get('seed', 0),
            'baseline_id': config.get('baseline_id', ''),
            'network_profile': config.get('network_profile', ''),
            'failure_cooldown_s': config.get('failure_cooldown_s', 0.0),
            'local_goal_frames_only': int(_bool_value(
                config.get('local_goal_frames_only', False)
            )),
            'allow_remote_frontier_fallback': int(_bool_value(
                config.get('allow_remote_frontier_fallback', False)
            )),
            'free_space_filter_enabled': int(_bool_value(
                config.get('free_space_filter_enabled', False)
            )),
            'free_space_radius_cells': config.get('free_space_radius_cells', 0),
            'frontier_validation_period_s': config.get(
                'frontier_validation_period_s', 0.0
            ),
            'min_goal_distance_m': config.get('min_goal_distance_m', 0.0),
            'success': int(bool(result.get('success', False))),
            'exploration_success': int(bool(result.get('exploration_success', False))),
            'return_success': int(bool(result.get('return_success', False))),
            'stop_reason': result.get('stop_reason', ''),
            'return_stop_reason': result.get('return_stop_reason', ''),
            'complete_time': duration,
            'completion_time_s': duration,
            'return_duration_s': _float(result, 'return_duration_s'),
            'total_duration_s': _float(result, 'total_duration_s', duration),
            'duration': duration,
            **timing_metrics,
            'frontier_events': self._count_rows('frontier_events.csv'),
            'blocks': self._count_rows('ground_truth_blocks.csv'),
            'network_decisions': self._count_rows('network_ground_truth.csv'),
            'transmitted_blocks': self._count_rows('transmitted_blocks.csv'),
            'transmitted_events': transmitted_events,
            'block_metric_rows': self._count_rows('block_metrics.csv'),
            'frontier_state_rows': self._count_rows('frontier_states.csv'),
            'graph_summary_rows': self._count_rows('graph_summary.csv'),
            'sync_mpdr': _float(sync_last, 'mpdr'),
            'sync_mpdl_mean': (
                sum(_float(item, 'missing_parent_detection_latency') for item in sync_rows) /
                len(sync_rows) if sync_rows else 0.0
            ),
            'sync_rbr': _float(sync_last, 'rbr'),
            'sync_recovery_latency_mean': (
                sum(_float(item, 'detection_to_recovery_latency') for item in sync_rows) /
                len(sync_rows) if sync_rows else 0.0
            ),
            'sync_fsdr': _float(sync_last, 'fsdr'),
            'sync_comparable_states': _int(sync_last, 'comparable_states'),
            'sync_disagree_states': _int(sync_last, 'disagree_states'),
            'sync_fsdr_defined': int(_int(sync_last, 'comparable_states') > 0),
            'selector_decisions': self._count_rows('selector_decisions.csv'),
            'duplicate_count': self._sum_column('coordination_metrics.csv', 'duplicate'),
            'stale_corrections': self._sum_column('coordination_metrics.csv', 'stale_correction'),
            'recovery_corrections': sum(
                _float(item, 'recovery_correction') for item in navigation_rows
            ),
            'wasted_travel_distance': sum(
                _float(item, 'wasted_travel_distance') for item in navigation_rows
            ),
            'navigation_failures': nav_failures,
            'nav_success_count': nav_successes,
            'navigation_failure_rate': (
                nav_failures / (nav_successes + nav_failures)
                if nav_successes + nav_failures else 0.0
            ),
            'assignment_conflict_duration_s': sum(
                _float(item, 'assignment_conflict_duration_s') for item in navigation_rows
            ),
            'explored_area_ratio': _float(
                result, 'final_coverage_ratio',
                _float(exploration_last, 'explored_area_ratio'),
            ),
            'coverage_mode': exploration_last.get('coverage_mode', ''),
            'team_distance': _float(exploration_last, 'team_distance'),
            'coverage_efficiency': _float(exploration_last, 'coverage_efficiency'),
            'total_dag_bytes': total_dag_bytes,
            'total_pose_bytes': total_pose_bytes,
            'total_recovery_bytes': recovery_bytes,
            'total_map_bytes': map_bytes,
            'bytes_per_frontier_event': (
                total_dag_bytes / transmitted_events if transmitted_events else 0.0
            ),
            'recovery_overhead_ratio': (
                recovery_bytes / total_dag_bytes if total_dag_bytes else 0.0
            ),
            'bandwidth_per_robot': (
                (total_dag_bytes + total_pose_bytes) / duration / robot_count
                if duration > 0.0 and robot_count > 0 else 0.0
            ),
            'dag_to_map_ratio': total_dag_bytes / map_bytes if map_bytes else 0.0,
            'territory_rows': self._count_rows('territory_metrics.csv'),
            'territory_overlap_ratio': self._mean_column(
                'territory_metrics.csv', 'territory_overlap_ratio'
            ),
            'frontier_other_territory_rate': self._mean_column(
                'territory_metrics.csv', 'selected_inside_other_territory'
            ),
            'growth_direction_separation': self._mean_column(
                'territory_metrics.csv', 'growth_direction_separation'
            ),
            'mean_region_influence': self._mean_column(
                'territory_metrics.csv', 'max_region_influence'
            ),
            'mean_heading_conflict': self._mean_column(
                'territory_metrics.csv', 'max_heading_conflict'
            ),
            'assignment_rows': self._count_rows('assignment_consistency.csv'),
            'assignment_conflicts': self._sum_column(
                'assignment_consistency.csv', 'conflict_detected',
            ),
            'assignment_consistency_rate': (
                consistent_assignments / comparable_assignments
                if comparable_assignments else 0.0
            ),
            'resource_rows': self._count_rows('resource_metrics.csv'),
            'cpu_avg_percent': (
                sum(resource_cpu) / len(resource_cpu) if resource_cpu else 0.0
            ),
            'cpu_peak_percent': max(resource_cpu, default=0.0),
            'rss_avg_mb': (
                sum(resource_rss) / len(resource_rss) if resource_rss else 0.0
            ),
            'rss_peak_mb': max(resource_rss, default=0.0),
            'robot_activity_rows': self._count_rows('robot_activity.csv'),
            'stalled_robot_count': sum(
                1 for item in robot_statistics if item['stall_event_count'] > 0
            ),
            'stall_event_count': sum(
                item['stall_event_count'] for item in robot_statistics
            ),
            'team_exploration_distance_m': sum(
                item['distance_exploration_m'] for item in robot_statistics
            ),
            'team_return_distance_m': sum(
                item['distance_return_m'] for item in robot_statistics
            ),
            'team_activity_distance_m': sum(
                item['distance_total_m'] for item in robot_statistics
            ),
        }
        run_writer = CsvWriter(self._run_dir / 'run_summary.csv', SUMMARY_FIELDS)
        run_writer.write(row)
        run_writer.close()
        if os.environ.get('T_DAFE_DISABLE_SHARED_SUMMARY') != '1':
            benchmark_writer = CsvWriter(
                self._output_dir / 'benchmark_summary.csv', SUMMARY_FIELDS
            )
            benchmark_writer.write(row)
            benchmark_writer.close()
        self.get_logger().info(f'Wrote run summary for {self._run_id}')
        return row

    def destroy_node(self):
        if not self._done and (self._run_dir / 'run_result.yaml').exists():
            self.write_summary()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ResultSummaryNode()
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
