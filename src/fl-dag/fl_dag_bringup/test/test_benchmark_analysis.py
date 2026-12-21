import csv

from fl_dag_bringup.benchmark_analysis import (
    _control_metrics, _corrected_sync_mpdr, _corrected_sync_rbr,
)


def _write_csv(path, fieldnames, rows):
    with path.open('w', newline='', encoding='utf-8') as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def test_corrected_sync_rbr_excludes_recovery_without_request(tmp_path):
    _write_csv(
        tmp_path / 'sync_summary.csv',
        ['requested_missing', 'recovered_blocks', 'rbr'],
        [{'requested_missing': 3, 'recovered_blocks': 4, 'rbr': 4 / 3}],
    )
    _write_csv(
        tmp_path / 'sync_metrics.csv',
        ['robot_id', 'block_id', 'request_time'],
        [
            {'robot_id': 'tb1', 'block_id': 'b1', 'request_time': 1.0},
            {'robot_id': 'tb1', 'block_id': 'b1', 'request_time': 1.0},
            {'robot_id': 'tb2', 'block_id': 'b2', 'request_time': 2.0},
            {'robot_id': 'tb3', 'block_id': 'unsolicited', 'request_time': 0.0},
        ],
    )

    assert _corrected_sync_rbr(tmp_path) == 2 / 3


def test_corrected_sync_rbr_is_zero_without_requests(tmp_path):
    _write_csv(
        tmp_path / 'sync_summary.csv',
        ['requested_missing', 'recovered_blocks', 'rbr'],
        [{'requested_missing': 0, 'recovered_blocks': 1, 'rbr': 0.0}],
    )
    _write_csv(
        tmp_path / 'sync_metrics.csv',
        ['robot_id', 'block_id', 'request_time'],
        [{'robot_id': 'tb1', 'block_id': 'b1', 'request_time': 0.0}],
    )

    assert _corrected_sync_rbr(tmp_path) == 0.0


def test_corrected_sync_mpdr_replays_actual_parent_availability(tmp_path):
    _write_csv(
        tmp_path / 'ground_truth_blocks.csv',
        ['block_id', 'parent_ids'],
        [
            {'block_id': 'p1', 'parent_ids': ''},
            {'block_id': 'p2', 'parent_ids': ''},
            {'block_id': 'child', 'parent_ids': 'p1|p2'},
        ],
    )
    _write_csv(
        tmp_path / 'block_metrics.csv',
        ['robot_id', 'action', 'block_id', 'related_block_id'],
        [
            {'robot_id': 'tb1', 'action': 0, 'block_id': 'p1'},
            {'robot_id': 'tb1', 'action': 2, 'block_id': 'child'},
            {
                'robot_id': 'tb1', 'action': 6, 'block_id': 'child',
                'related_block_id': 'p2',
            },
            {'robot_id': 'tb1', 'action': 4, 'block_id': 'child'},
            {'robot_id': 'tb1', 'action': 4, 'block_id': 'p2'},
        ],
    )

    assert _corrected_sync_mpdr(tmp_path) == 1.0


def test_corrected_sync_mpdr_counts_undetected_actual_parent(tmp_path):
    _write_csv(
        tmp_path / 'ground_truth_blocks.csv',
        ['block_id', 'parent_ids'],
        [
            {'block_id': 'p1', 'parent_ids': ''},
            {'block_id': 'p2', 'parent_ids': ''},
            {'block_id': 'child', 'parent_ids': 'p1|p2'},
        ],
    )
    _write_csv(
        tmp_path / 'block_metrics.csv',
        ['robot_id', 'action', 'block_id', 'related_block_id'],
        [
            {'robot_id': 'tb1', 'action': 2, 'block_id': 'child'},
            {
                'robot_id': 'tb1', 'action': 6, 'block_id': 'child',
                'related_block_id': 'p1',
            },
            {'robot_id': 'tb1', 'action': 4, 'block_id': 'child'},
        ],
    )

    assert _corrected_sync_mpdr(tmp_path) == 0.5


def test_corrected_sync_mpdr_ignores_false_positive_detection(tmp_path):
    _write_csv(
        tmp_path / 'ground_truth_blocks.csv',
        ['block_id', 'parent_ids'],
        [
            {'block_id': 'p1', 'parent_ids': ''},
            {'block_id': 'child', 'parent_ids': 'p1'},
        ],
    )
    _write_csv(
        tmp_path / 'block_metrics.csv',
        ['robot_id', 'action', 'block_id', 'related_block_id'],
        [
            {'robot_id': 'tb1', 'action': 0, 'block_id': 'p1'},
            {'robot_id': 'tb1', 'action': 2, 'block_id': 'child'},
            {
                'robot_id': 'tb1', 'action': 6, 'block_id': 'child',
                'related_block_id': 'not_missing',
            },
        ],
    )

    assert _corrected_sync_mpdr(tmp_path) == 0.0


def test_recovery_correction_requires_same_replayed_applied_event(tmp_path):
    _write_csv(
        tmp_path / 'block_events.csv',
        ['block_id', 'event_id', 'frontier_id', 'event_type'],
        [{'block_id': 'recovered_block', 'event_id': 'terminal_event',
          'frontier_id': 'frontier_1', 'event_type': 5}],
    )
    _write_csv(
        tmp_path / 'block_metrics.csv',
        ['robot_id', 'action', 'block_id', 'event_id', 'sim_time'],
        [
            {'robot_id': 'tb1', 'action': 9, 'block_id': 'recovered_block',
             'sim_time': 2.0},
            {'robot_id': 'tb1', 'action': 11, 'block_id': 'recovered_block',
             'event_id': 'terminal_event', 'sim_time': 2.1},
        ],
    )
    _write_csv(
        tmp_path / 'frontier_states.csv',
        ['robot_id', 'frontier_id', 'last_block_id', 'last_event_id', 'sim_time'],
        [{'robot_id': 'tb1', 'frontier_id': 'frontier_1',
          'last_block_id': 'recovered_block', 'last_event_id': 'terminal_event',
          'sim_time': 2.2}],
    )
    _write_csv(
        tmp_path / 'selector_decisions.csv',
        ['robot_id', 'decision_type', 'frontier_id', 'sim_time',
         'cause_block_id', 'cause_event_id'],
        [
            {'robot_id': 'tb1', 'decision_type': 0,
             'frontier_id': 'frontier_1', 'sim_time': 1.0},
            {'robot_id': 'tb1', 'decision_type': 5,
             'frontier_id': 'frontier_1', 'sim_time': 2.3,
             'cause_block_id': 'recovered_block', 'cause_event_id': 'other_event'},
        ],
    )
    result = _control_metrics(tmp_path, 10.0)
    assert result['recovery_invalidation_opportunities'] == 1
    assert result['valid_recovery_corrections'] == 0
    assert result['recovery_opportunities_without_correction'] == 1

    _write_csv(
        tmp_path / 'selector_decisions.csv',
        ['robot_id', 'decision_type', 'frontier_id', 'sim_time',
         'cause_block_id', 'cause_event_id'],
        [
            {'robot_id': 'tb1', 'decision_type': 0,
             'frontier_id': 'frontier_1', 'sim_time': 1.0},
            {'robot_id': 'tb1', 'decision_type': 5,
             'frontier_id': 'frontier_1', 'sim_time': 2.3,
             'cause_block_id': 'recovered_block',
             'cause_event_id': 'terminal_event'},
        ],
    )
    result = _control_metrics(tmp_path, 10.0)
    assert result['valid_recovery_corrections'] == 0
    assert result['recovery_opportunities_without_correction'] == 1

    _write_csv(
        tmp_path / 'causal_trace.csv',
        ['robot_id', 'stage', 'monotonic_ns', 'parent_block_id', 'block_id', 'event_id',
         'frontier_id', 'goal_uuid', 'nav_status'],
        [
            {'robot_id': 'tb1', 'stage': 'GOAL_ACCEPTED',
             'monotonic_ns': 1_000_000_000, 'frontier_id': 'frontier_1',
             'goal_uuid': 'goal_1'},
            {'robot_id': 'tb1', 'stage': 'MISSING_DETECTED',
             'monotonic_ns': 1_600_000_000,
             'parent_block_id': 'recovered_block'},
            {'robot_id': 'tb1', 'stage': 'REQUESTED',
             'monotonic_ns': 1_700_000_000, 'block_id': 'recovered_block'},
            {'robot_id': 'tb1', 'stage': 'RECEIVED',
             'monotonic_ns': 1_900_000_000, 'block_id': 'recovered_block'},
            {'robot_id': 'tb1', 'stage': 'RECOVERED',
             'monotonic_ns': 2_000_000_000, 'block_id': 'recovered_block'},
            {'robot_id': 'tb1', 'stage': 'REPLAYED',
             'monotonic_ns': 2_100_000_000, 'block_id': 'recovered_block',
             'event_id': 'terminal_event', 'frontier_id': 'frontier_1'},
            {'robot_id': 'tb1', 'stage': 'REDUCER_APPLIED',
             'monotonic_ns': 2_200_000_000, 'block_id': 'recovered_block',
             'event_id': 'terminal_event', 'frontier_id': 'frontier_1'},
            {'robot_id': 'tb1', 'stage': 'SNAPSHOT_PUBLISHED',
             'monotonic_ns': 2_250_000_000, 'block_id': 'recovered_block',
             'event_id': 'terminal_event', 'frontier_id': 'frontier_1'},
            {'robot_id': 'tb1', 'stage': 'SNAPSHOT_RECEIVED',
             'monotonic_ns': 2_300_000_000, 'block_id': 'recovered_block',
             'event_id': 'terminal_event', 'frontier_id': 'frontier_1'},
            {'robot_id': 'tb1', 'stage': 'CANCEL_REQUESTED',
             'monotonic_ns': 2_400_000_000, 'block_id': 'recovered_block',
             'event_id': 'terminal_event', 'frontier_id': 'frontier_1',
             'goal_uuid': 'goal_1'},
            {'robot_id': 'tb1', 'stage': 'CANCEL_ACKNOWLEDGED',
             'monotonic_ns': 2_500_000_000, 'block_id': 'recovered_block',
             'event_id': 'terminal_event', 'frontier_id': 'frontier_1',
             'goal_uuid': 'goal_1'},
            {'robot_id': 'tb1', 'stage': 'GOAL_RESULT',
             'monotonic_ns': 2_600_000_000, 'frontier_id': 'frontier_1',
             'goal_uuid': 'goal_1', 'nav_status': 5},
            {'robot_id': 'tb1', 'stage': 'GOAL_ACCEPTED',
             'monotonic_ns': 2_700_000_000, 'frontier_id': 'frontier_2',
             'goal_uuid': 'goal_2'},
        ],
    )
    result = _control_metrics(tmp_path, 10.0)
    assert result['valid_recovery_corrections'] == 1
    assert result['confirmed_recovery_corrections_with_new_goal'] == 1
    assert result['correction_latency_median_s'] == 0.5
