import csv
import json

import rclpy
from rclpy.parameter import Parameter

from fl_dag_eval.result_summary_node import ResultSummaryNode


def write_csv(path, fieldnames, rows):
    with path.open('w', newline='', encoding='utf-8') as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for row in rows:
            writer.writerow(row)


def test_result_summary_collects_run_outputs(tmp_path):
    run_dir = tmp_path / 'run_a'
    run_dir.mkdir()
    (run_dir / 'run_config.yaml').write_text(
        json.dumps({
            'baseline_id': 'B6',
            'network_profile': 'N2',
            'min_goal_distance_m': 0.5,
        }),
        encoding='utf-8',
    )
    (run_dir / 'run_result.yaml').write_text(
        json.dumps({
            'success': True,
            'exploration_success': True,
            'return_success': True,
            'stop_reason': 'manual_stop',
            'return_stop_reason': 'all_robots_returned',
            'completion_time_s': 12.5,
            'return_duration_s': 3.0,
            'total_duration_s': 15.5,
        }),
        encoding='utf-8',
    )
    write_csv(run_dir / 'frontier_events.csv', ['event_id'], [{'event_id': 'e1'}])
    write_csv(run_dir / 'ground_truth_blocks.csv', ['block_id'], [{'block_id': 'b1'}])
    write_csv(run_dir / 'network_ground_truth.csv', ['message_id'], [{'message_id': 'm1'}])
    write_csv(run_dir / 'block_metrics.csv', ['block_id'], [{'block_id': 'b1'}])
    write_csv(
        run_dir / 'sync_summary.csv',
        ['mpdr', 'rbr', 'fsdr'],
        [{'mpdr': 1.0, 'rbr': 0.5, 'fsdr': 0.0}],
    )
    write_csv(
        run_dir / 'coordination_metrics.csv',
        ['duplicate', 'stale_correction'],
        [{'duplicate': 1, 'stale_correction': 0}],
    )
    write_csv(
        run_dir / 'exploration_metrics.csv',
        ['explored_area_ratio', 'total_dag_bytes', 'total_recovery_bytes'],
        [{'explored_area_ratio': 0.42, 'total_dag_bytes': 100, 'total_recovery_bytes': 20}],
    )
    write_csv(
        run_dir / 'territory_metrics.csv',
        ['max_region_influence', 'max_heading_conflict'],
        [{'max_region_influence': 0.3, 'max_heading_conflict': 0.2}],
    )
    write_csv(
        run_dir / 'assignment_consistency.csv',
        ['conflict_detected'],
        [{'conflict_detected': 1}],
    )
    write_csv(run_dir / 'resource_metrics.csv', ['pid'], [{'pid': 1}])
    write_csv(
        run_dir / 'robot_activity.csv',
        [
            'robot_id', 'sim_time', 'phase', 'distance_exploration_m',
            'distance_return_m', 'distance_total_m', 'moving_time_s',
            'stationary_time_s', 'max_stationary_duration_s',
            'average_speed_mps', 'distance_to_start_m', 'stall_event_count',
            'detail',
        ],
        [{
            'robot_id': 'tb1', 'sim_time': 20.0, 'phase': 'returned',
            'distance_exploration_m': 8.0, 'distance_return_m': 2.0,
            'distance_total_m': 10.0, 'moving_time_s': 9.0,
            'stationary_time_s': 6.0, 'max_stationary_duration_s': 2.0,
            'average_speed_mps': 0.5, 'distance_to_start_m': 0.1,
            'stall_event_count': 1, 'detail': 'nav_status=4',
        }],
    )

    rclpy.init()
    node = ResultSummaryNode()
    node.set_parameters([
        Parameter('run_id', Parameter.Type.STRING, 'run_a'),
        Parameter('output_dir', Parameter.Type.STRING, str(tmp_path)),
    ])
    node._run_id = 'run_a'
    node._output_dir = tmp_path
    node._run_dir = run_dir
    try:
        row = node.write_summary()
    finally:
        node.destroy_node()
        rclpy.shutdown()

    assert row['baseline_id'] == 'B6'
    assert row['network_profile'] == 'N2'
    assert row['min_goal_distance_m'] == 0.5
    assert row['frontier_events'] == 1
    assert row['sync_rbr'] == 0.5
    assert row['completion_time_s'] == 12.5
    assert row['return_duration_s'] == 3.0
    assert row['team_activity_distance_m'] == 10.0
    assert row['stall_event_count'] == 1
    assert (run_dir / 'run_summary.csv').exists()
    assert (run_dir / 'robot_statistics.csv').exists()
    assert (tmp_path / 'benchmark_summary.csv').exists()
