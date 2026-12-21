import argparse
import csv
import gzip
import itertools
import json
import math
from pathlib import Path
import statistics
import sys

from .benchmark_runner import (
    DATA_SCHEMA_VERSION, REQUIRED_CSV, VALID_STOP_REASONS,
)


TERMINAL_EVENT_TYPES = {5, 8, 9, 10, 12}
SELECTED = 0
CANCELLED_STALE = 5
REPLAYED = 11
MISSING_DETECTED = 6
RECOVERED = 9
CREATED = 0
RX = 2
ACCEPTED = 4
DUPLICATE = 5
BLACKOUT = 3


def _csv_values(value, cast=str):
    return [cast(item.strip()) for item in value.split(',') if item.strip()]


def _open_csv(run_dir: Path, filename: str):
    path = run_dir / filename
    if path.exists():
        return path.open(newline='', encoding='utf-8')
    compressed = path.with_suffix(path.suffix + '.gz')
    if compressed.exists():
        return gzip.open(compressed, mode='rt', newline='', encoding='utf-8')
    return None


def _rows(run_dir: Path, filename: str):
    handle = _open_csv(run_dir, filename)
    if handle is None:
        return []
    with handle:
        return list(csv.DictReader(handle))


def _float(row, key, default=0.0):
    try:
        return float(row.get(key, default) or default)
    except (TypeError, ValueError):
        return default


def _int(row, key, default=0):
    try:
        return int(float(row.get(key, default) or default))
    except (TypeError, ValueError):
        return default


def _load_json(path: Path):
    try:
        return json.loads(path.read_text(encoding='utf-8'))
    except (OSError, json.JSONDecodeError):
        return {}


def validate_run(run_dir: Path):
    errors = []
    config = _load_json(run_dir / 'run_config.yaml')
    result = _load_json(run_dir / 'run_result.yaml')
    if int(config.get('data_schema_version', 0)) < DATA_SCHEMA_VERSION:
        errors.append('old_schema')
    if result.get('stop_reason') not in VALID_STOP_REASONS:
        errors.append('invalid_stop_reason')
    if not (run_dir / 'run_summary.csv').exists():
        errors.append('missing_run_summary')
    for filename in REQUIRED_CSV:
        if not (run_dir / filename).exists() and not (
            run_dir / filename
        ).with_suffix(Path(filename).suffix + '.gz').exists():
            errors.append(f'missing:{filename}')
    causal_rows = _rows(run_dir, 'causal_trace.csv')
    if not causal_rows:
        errors.append('missing_causal_events')
    elif any(
        row.get('run_id') != config.get('run_id')
        or row.get('attempt_id') != config.get('attempt_id')
        for row in causal_rows
    ):
        errors.append('causal_trace_identity_mismatch')
    return config, result, errors


def _event_delivery_metrics(run_dir: Path):
    events_by_block = {}
    for row in _rows(run_dir, 'block_events.csv'):
        events_by_block.setdefault(row['block_id'], []).append(row['event_id'])
    replayed = {
        (row['robot_id'], row['event_id'])
        for row in _rows(run_dir, 'block_metrics.csv')
        if _int(row, 'action') == REPLAYED and row.get('event_id')
    }
    detected = {
        (row['robot_id'], row['related_block_id'])
        for row in _rows(run_dir, 'block_metrics.csv')
        if _int(row, 'action') == MISSING_DETECTED and row.get('related_block_id')
    }
    expected = replayed_count = silent = 0
    for row in _rows(run_dir, 'network_ground_truth.csv'):
        if row.get('channel') != 'blocks':
            continue
        block_id = row.get('message_id', '')
        receiver = row.get('receiver', '')
        for event_id in events_by_block.get(block_id, []):
            expected += 1
            if (receiver, event_id) in replayed:
                replayed_count += 1
            elif (receiver, block_id) not in detected:
                silent += 1
    return {
        'expected_remote_events': expected,
        'replayed_remote_events': replayed_count,
        'silent_missing_events': silent,
        'selr': silent / expected if expected else 0.0,
        'replay_correctness': replayed_count / expected if expected else 0.0,
    }


def _corrected_sync_rbr(run_dir: Path):
    """Recompute RBR using only recoveries with a matching request.

    Older evaluator output counted every RECOVERED trace in the numerator,
    including unsolicited/late broadcast arrivals.  RBR is defined over
    requested missing blocks, so those recoveries must not increase it.
    """
    summary_rows = _rows(run_dir, 'sync_summary.csv')
    if not summary_rows:
        return None
    requested = _int(summary_rows[-1], 'requested_missing')
    if requested <= 0:
        return 0.0
    recovered_requested = {
        (row.get('robot_id', ''), row.get('block_id', ''))
        for row in _rows(run_dir, 'sync_metrics.csv')
        if (
            row.get('robot_id') and row.get('block_id') and
            _float(row, 'request_time') > 0.0
        )
    }
    return min(len(recovered_requested), requested) / requested


def _block_parent_graph(run_dir: Path):
    graph = {}
    has_parent_graph = False
    for filename in ('ground_truth_blocks.csv', 'transmitted_blocks.csv'):
        for row in _rows(run_dir, filename):
            block_id = row.get('block_id', '')
            if not block_id:
                continue
            if 'parent_ids' not in row:
                continue
            has_parent_graph = True
            parent_ids = tuple(
                item for item in row.get('parent_ids', '').split('|') if item
            )
            graph.setdefault(block_id, parent_ids)
    return graph if has_parent_graph else None


def _corrected_sync_mpdr(run_dir: Path):
    """Compute MPDR from actual missing-parent opportunities.

    A parent is actually missing when a robot receives a child block before
    that parent is locally available.  Parent relationships come from the
    ground-truth block graph, while local availability and detections are
    replayed from the ordered SyncTrace rows in block_metrics.csv.
    """
    graph = _block_parent_graph(run_dir)
    if graph is None:
        return None
    available = {}
    actual_missing = set()
    detected = set()
    for row in _rows(run_dir, 'block_metrics.csv'):
        robot = row.get('robot_id', '')
        if not robot:
            continue
        action = _int(row, 'action')
        block_id = row.get('block_id', '')
        robot_available = available.setdefault(robot, set())
        if action == RX and block_id:
            for parent_id in graph.get(block_id, ()):
                if parent_id not in robot_available:
                    actual_missing.add((robot, parent_id))
        elif action in {CREATED, ACCEPTED, DUPLICATE} and block_id:
            robot_available.add(block_id)
        elif action == MISSING_DETECTED:
            parent_id = row.get('related_block_id', '')
            if parent_id:
                detected.add((robot, parent_id))
    if not actual_missing:
        return 0.0
    return len(detected & actual_missing) / len(actual_missing)


def _goal_intervals(selector_rows, duration):
    active = {}
    intervals = []
    for row in sorted(selector_rows, key=lambda item: _float(item, 'sim_time')):
        robot = row.get('robot_id', '')
        timestamp = _float(row, 'sim_time')
        decision = _int(row, 'decision_type')
        if decision == SELECTED:
            previous = active.pop(robot, None)
            if previous:
                intervals.append((*previous, timestamp))
            active[robot] = (robot, row.get('frontier_id', ''), timestamp)
        elif decision in {2, 3, 4, 5}:
            previous = active.pop(robot, None)
            if previous:
                intervals.append((*previous, timestamp))
    for previous in active.values():
        intervals.append((*previous, duration))
    return intervals


def _confirmed_causal_corrections(run_dir: Path, opportunities):
    """Require a source event to reach Nav2 cancellation and its final result.

    Monotonic timestamps are comparable across the processes on the same host.
    Historical runs without causal_trace.csv cannot establish this chain.
    """
    rows = _rows(run_dir, 'causal_trace.csv')
    if not rows:
        return set(), [], [], [], 0, []
    rows = sorted(rows, key=lambda row: _int(row, 'monotonic_ns'))

    def first_after(stage, robot, threshold, **fields):
        return next((
            row for row in rows
            if row.get('stage') == stage and row.get('robot_id') == robot
            and _int(row, 'monotonic_ns') > threshold
            and all(row.get(key) == value for key, value in fields.items())
        ), None)

    corrected = set()
    latencies = []
    replay_to_request = []
    replay_to_ack = []
    with_new_goal = 0
    details = []
    used_goal_uuids = set()
    for index, (robot, frontier, block_id, event_id, _) in enumerate(opportunities):
        detected = first_after(
            'MISSING_DETECTED', robot, 0, parent_block_id=block_id
        )
        if detected is None:
            continue
        requested = first_after(
            'REQUESTED', robot, _int(detected, 'monotonic_ns'), block_id=block_id
        )
        if requested is None:
            continue
        received = first_after(
            'RECEIVED', robot, _int(requested, 'monotonic_ns'), block_id=block_id
        )
        if received is None:
            continue
        recovered = first_after(
            'RECOVERED', robot, _int(received, 'monotonic_ns'), block_id=block_id
        )
        if recovered is None:
            continue
        cursor = _int(recovered, 'monotonic_ns')
        replay_ns = None
        for stage in (
            'REPLAYED', 'REDUCER_APPLIED', 'SNAPSHOT_PUBLISHED',
            'SNAPSHOT_RECEIVED',
        ):
            item = first_after(
                stage, robot, cursor, block_id=block_id,
                event_id=event_id, frontier_id=frontier,
            )
            if item is None:
                break
            cursor = _int(item, 'monotonic_ns')
            if stage == 'REPLAYED':
                replay_ns = cursor
        else:
            request = first_after(
                'CANCEL_REQUESTED', robot, cursor,
                block_id=block_id, event_id=event_id, frontier_id=frontier,
            )
            if request is None or not request.get('goal_uuid'):
                continue
            goal_uuid = request['goal_uuid']
            if goal_uuid in used_goal_uuids:
                continue
            accepted = next((
                row for row in rows
                if row.get('stage') == 'GOAL_ACCEPTED'
                and row.get('robot_id') == robot
                and row.get('frontier_id') == frontier
                and row.get('goal_uuid') == goal_uuid
                and _int(row, 'monotonic_ns') < _int(recovered, 'monotonic_ns')
            ), None)
            if accepted is None:
                continue
            ack = first_after(
                'CANCEL_ACKNOWLEDGED', robot,
                _int(request, 'monotonic_ns'), goal_uuid=goal_uuid,
                block_id=block_id, event_id=event_id, frontier_id=frontier,
            )
            if ack is None:
                continue
            result = first_after(
                'GOAL_RESULT', robot, _int(ack, 'monotonic_ns'),
                goal_uuid=goal_uuid, frontier_id=frontier,
            )
            if result is None or result.get('nav_status') != '5':
                continue
            used_goal_uuids.add(goal_uuid)
            corrected.add(index)
            latencies.append(
                (_int(ack, 'monotonic_ns') - _int(recovered, 'monotonic_ns')) / 1e9
            )
            replay_to_request.append(
                (_int(request, 'monotonic_ns') - replay_ns) / 1e9
            )
            replay_to_ack.append(
                (_int(ack, 'monotonic_ns') - replay_ns) / 1e9
            )
            new_goal = next((row for row in rows
                if row.get('stage') == 'GOAL_ACCEPTED'
                and row.get('robot_id') == robot
                and row.get('frontier_id') != frontier
                and _int(row, 'monotonic_ns') > _int(result, 'monotonic_ns')
            ), None)
            if new_goal:
                with_new_goal += 1
            details.append({
                'opportunity_index': index,
                'robot_id': robot, 'frontier_id': frontier,
                'block_id': block_id, 'event_id': event_id,
                'goal_uuid': goal_uuid,
                'detected_sim_time': _float(detected, 'sim_time'),
                'recovered_sim_time': _float(recovered, 'sim_time'),
                'cancel_ack_sim_time': _float(ack, 'sim_time'),
                'detection_to_recovery_s': (
                    _int(recovered, 'monotonic_ns') - _int(detected, 'monotonic_ns')
                ) / 1e9,
                'recovery_to_cancel_ack_s': latencies[-1],
                'replay_to_cancel_request_s': replay_to_request[-1],
                'replay_to_cancel_ack_s': replay_to_ack[-1],
                'new_goal_after_cancel': int(bool(new_goal)),
            })
    return corrected, latencies, replay_to_request, replay_to_ack, with_new_goal, details


def _recovery_opportunities(run_dir: Path, duration: float):
    block_events = {}
    for row in _rows(run_dir, 'block_events.csv'):
        block_events.setdefault(row.get('block_id', ''), []).append(row)
    intervals = _goal_intervals(_rows(run_dir, 'selector_decisions.csv'), duration)
    recovered = [
        row for row in _rows(run_dir, 'block_metrics.csv')
        if _int(row, 'action') == RECOVERED
    ]
    opportunities = []
    for row in recovered:
        robot = row.get('robot_id', '')
        block_id = row.get('block_id', '')
        timestamp = _float(row, 'sim_time')
        terminal_events = {
            (event.get('frontier_id', ''), event.get('event_id', ''))
            for event in block_events.get(block_id, [])
            if _int(event, 'event_type') in TERMINAL_EVENT_TYPES
            and event.get('frontier_id') and event.get('event_id')
        }
        for interval_robot, frontier, start, end in intervals:
            if interval_robot != robot or not start <= timestamp <= end:
                continue
            for event_frontier, event_id in terminal_events:
                if frontier == event_frontier:
                    opportunities.append((robot, frontier, block_id, event_id, timestamp))
    return opportunities


def _control_metrics(run_dir: Path, duration: float):
    selector = _rows(run_dir, 'selector_decisions.csv')
    terminal_time = {}
    for row in _rows(run_dir, 'frontier_events.csv'):
        if _int(row, 'event_type') in TERMINAL_EVENT_TYPES:
            frontier = row.get('frontier_id', '')
            terminal_time[frontier] = min(
                terminal_time.get(frontier, math.inf), _float(row, 'sim_time')
            )
    opportunities = _recovery_opportunities(run_dir, duration)
    cancellations = [row for row in selector if _int(row, 'decision_type') == CANCELLED_STALE]
    correct_cancellations = 0
    recovery_cancellations = 0
    for row in cancellations:
        timestamp = _float(row, 'sim_time')
        frontier = row.get('frontier_id', '')
        if row.get('cause_block_id') or row.get('cause_event_id'):
            recovery_cancellations += 1
        if terminal_time.get(frontier, math.inf) <= timestamp:
            correct_cancellations += 1
    (corrected, correction_latencies, replay_to_request,
     replay_to_ack, with_new_goal, _) = _confirmed_causal_corrections(
        run_dir, opportunities
    )
    stale_navigation = sum(
        1 for row in selector
        if _int(row, 'decision_type') == SELECTED and
        terminal_time.get(row.get('frontier_id', ''), math.inf) <= _float(row, 'sim_time')
    )
    wasted_distance = 0.0
    odom_by_robot = {}
    for row in _rows(run_dir, 'odometry_metrics.csv'):
        odom_by_robot.setdefault(row.get('robot_id', ''), []).append(row)
    for robot_rows in odom_by_robot.values():
        ordered = sorted(robot_rows, key=lambda item: _float(item, 'sim_time'))
        for previous, current in zip(ordered, ordered[1:]):
            frontier = previous.get('active_frontier_id', '')
            if not frontier:
                continue
            if terminal_time.get(frontier, math.inf) <= _float(previous, 'sim_time'):
                wasted_distance += max(
                    0.0,
                    _float(current, 'distance_total') - _float(previous, 'distance_total'),
                )
    return {
        'recovery_invalidation_opportunities': len(opportunities),
        'valid_recovery_corrections': len(corrected),
        'confirmed_recovery_corrections_with_new_goal': with_new_goal,
        'correction_latency_median_s': (
            statistics.median(correction_latencies) if correction_latencies else 0.0
        ),
        'correction_latency_p95_s': (
            sorted(correction_latencies)[math.ceil(.95 * len(correction_latencies)) - 1]
            if correction_latencies else 0.0
        ),
        'replay_to_cancel_request_median_s': (
            statistics.median(replay_to_request) if replay_to_request else 0.0
        ),
        'replay_to_cancel_ack_median_s': (
            statistics.median(replay_to_ack) if replay_to_ack else 0.0
        ),
        'replay_to_cancel_ack_p95_s': (
            sorted(replay_to_ack)[math.ceil(.95 * len(replay_to_ack)) - 1]
            if replay_to_ack else 0.0
        ),
        'recovery_opportunities_without_correction': len(opportunities) - len(corrected),
        'rtcr': len(corrected) / len(opportunities) if opportunities else 0.0,
        'stale_navigation_count': stale_navigation,
        'goal_cancellation_correctness': (
            correct_cancellations / recovery_cancellations
            if recovery_cancellations else 0.0
        ),
        'wasted_travel_distance_gt': wasted_distance,
    }


def _blackout_clusters(network_rows):
    times = sorted(
        _float(row, 'sim_time') for row in network_rows
        if _int(row, 'decision') == BLACKOUT
    )
    clusters = []
    for timestamp in times:
        if not clusters or timestamp - clusters[-1][-1] > 5.0:
            clusters.append([timestamp])
        else:
            clusters[-1].append(timestamp)
    return [(items[0], items[-1]) for items in clusters]


def _clar(run_dir: Path, duration: float):
    blackouts = _blackout_clusters(_rows(run_dir, 'network_ground_truth.csv'))
    if not blackouts:
        return 0.0
    divergence = {}
    for row in _rows(run_dir, 'frontier_divergence.csv'):
        timestamp = round(_float(row, 'sim_time'), 3)
        counts = divergence.setdefault(timestamp, [0, 0])
        counts[0] += 1
        counts[1] += _int(row, 'disagree')
    latencies = []
    ordered = sorted(divergence.items())
    for _, reconnect in blackouts:
        zero_start = None
        zero_samples = 0
        resolved = None
        for timestamp, (comparable, disagree) in ordered:
            if timestamp < reconnect or comparable <= 0:
                continue
            if disagree == 0:
                if zero_start is None:
                    zero_start = timestamp
                zero_samples += 1
                if zero_samples >= 3:
                    resolved = zero_start
                    break
            else:
                zero_start = None
                zero_samples = 0
        latencies.append(
            max(0.0, (resolved if resolved is not None else duration) - reconnect)
        )
    return sum(latencies) / len(latencies) if latencies else 0.0


def analyze_run(run_dir: Path):
    config, result, errors = validate_run(run_dir)
    summary_rows = _rows(run_dir, 'run_summary.csv')
    summary = summary_rows[-1] if summary_rows else {}
    duration = float(result.get('duration', 0.0) or 0.0)
    output = dict(summary)
    output.update(_event_delivery_metrics(run_dir))
    corrected_mpdr = _corrected_sync_mpdr(run_dir)
    if corrected_mpdr is not None:
        output['sync_mpdr'] = corrected_mpdr
    corrected_rbr = _corrected_sync_rbr(run_dir)
    if corrected_rbr is not None:
        output['sync_rbr'] = corrected_rbr
    output.update(_control_metrics(run_dir, duration))
    output['clar_after_blackout'] = _clar(run_dir, duration)
    output['data_valid'] = int(not errors)
    output['validation_errors'] = '|'.join(errors)
    output['artifact_bytes'] = sum(
        item.stat().st_size for item in run_dir.rglob('*') if item.is_file()
    )
    return config, result, output, errors


def _write_csv(path: Path, rows):
    if not rows:
        return
    fieldnames = []
    for row in rows:
        for key in row:
            if key not in fieldnames:
                fieldnames.append(key)
    temp = path.with_suffix(path.suffix + '.tmp')
    with temp.open('w', newline='', encoding='utf-8') as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    temp.replace(path)


def _aggregate(rows, keys, metrics):
    groups = {}
    for row in rows:
        key = tuple(row.get(item, '') for item in keys)
        groups.setdefault(key, []).append(row)
    output = []
    for key, members in sorted(groups.items()):
        item = dict(zip(keys, key))
        item['run_count'] = len(members)
        item['success_rate'] = sum(_float(row, 'success') for row in members) / len(members)
        for metric in metrics:
            values = [_float(row, metric) for row in members]
            item[f'{metric}_mean'] = sum(values) / len(values)
            item[f'{metric}_std'] = statistics.stdev(values) if len(values) > 1 else 0.0
        output.append(item)
    return output


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description='Audit and aggregate T-DAFE benchmark data.')
    parser.add_argument('--output-dir', type=Path, required=True)
    parser.add_argument('--report-dir', type=Path)
    parser.add_argument('--maps', default='wall_5,wall_7')
    parser.add_argument('--robot-counts', default='2,3,4,5,6')
    parser.add_argument('--seeds', default='2,4,6,8,10')
    parser.add_argument('--baselines', default='B1,B2,B3,B4,B5,B6')
    parser.add_argument('--profiles', default='N0,N1,N2,N3,N4')
    parser.add_argument('--strict', action='store_true')
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    output_dir = args.output_dir.resolve()
    report_dir = (args.report_dir or output_dir / 'analysis').resolve()
    report_dir.mkdir(parents=True, exist_ok=True)
    expected = {
        f'{map_id}_r{robots}_s{seed}_{baseline}_{profile}'
        for map_id, robots, seed, baseline, profile in itertools.product(
            _csv_values(args.maps), _csv_values(args.robot_counts, int),
            _csv_values(args.seeds, int), _csv_values(args.baselines),
            _csv_values(args.profiles),
        )
    }
    rows = []
    invalid = {}
    observed = set()
    for run_dir in sorted(item for item in output_dir.iterdir() if item.is_dir()):
        if run_dir.name in {'analysis', 'failed_attempts'}:
            continue
        config, result, row, errors = analyze_run(run_dir)
        run_id = str(config.get('run_id') or run_dir.name)
        observed.add(run_id)
        rows.append(row)
        if errors:
            invalid[run_id] = errors
    missing = sorted(expected - observed)
    unexpected = sorted(observed - expected)
    valid_expected = sorted((expected & observed) - set(invalid))
    audit = {
        'data_schema_version': DATA_SCHEMA_VERSION,
        'expected_runs': len(expected),
        'observed_runs': len(observed),
        'valid_expected_runs': len(valid_expected),
        'missing_runs': missing,
        'invalid_runs': invalid,
        'unexpected_runs': unexpected,
        'complete': not missing and not invalid,
    }
    (report_dir / 'matrix_audit.json').write_text(
        json.dumps(audit, indent=2, sort_keys=True), encoding='utf-8'
    )
    (report_dir / 'missing_runs.txt').write_text(
        '\n'.join(missing) + ('\n' if missing else ''), encoding='utf-8'
    )
    _write_csv(report_dir / 'per_run_paper_metrics.csv', rows)
    common_metrics = [
        'duration', 'explored_area_ratio', 'team_distance', 'coverage_efficiency',
        'selr', 'sync_mpdr', 'sync_rbr', 'sync_fsdr', 'replay_correctness',
        'clar_after_blackout', 'rtcr', 'stale_navigation_count',
        'wasted_travel_distance_gt', 'duplicate_count',
        'territory_overlap_ratio', 'frontier_other_territory_rate',
        'growth_direction_separation', 'assignment_consistency_rate',
        'bandwidth_per_robot', 'recovery_overhead_ratio',
        'cpu_avg_percent', 'cpu_peak_percent', 'rss_avg_mb', 'rss_peak_mb',
    ]
    _write_csv(
        report_dir / 'table_scalability.csv',
        _aggregate(rows, ['baseline_id', 'robot_count'], common_metrics),
    )
    _write_csv(
        report_dir / 'table_network_robustness.csv',
        _aggregate(rows, ['baseline_id', 'network_profile'], common_metrics),
    )
    _write_csv(
        report_dir / 'table_ablation.csv',
        _aggregate(
            [row for row in rows if row.get('baseline_id') in {'B3', 'B4', 'B5', 'B6'}],
            ['baseline_id'], common_metrics,
        ),
    )
    _write_csv(
        report_dir / 'table_map_results.csv',
        _aggregate(rows, ['baseline_id', 'map_id'], common_metrics),
    )
    print(
        f"Benchmark audit: valid={len(valid_expected)}/{len(expected)} "
        f"missing={len(missing)} invalid={len(invalid)}",
        flush=True,
    )
    return 1 if args.strict and not audit['complete'] else 0


if __name__ == '__main__':
    sys.exit(main())
