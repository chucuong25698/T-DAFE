#!/usr/bin/env python3
"""Verify the injected block-event-goal chain in four controlled runs."""

import argparse
import csv
import json
from pathlib import Path

from round2_frozen_runner import WORKSPACE, sha256_file


STAGES = (
    'MISSING_DETECTED', 'REQUESTED', 'RECEIVED', 'RECOVERED',
    'REPLAYED', 'REDUCER_APPLIED', 'SNAPSHOT_PUBLISHED',
    'SNAPSHOT_RECEIVED', 'CANCEL_REQUESTED',
    'CANCEL_ACKNOWLEDGED', 'GOAL_RESULT',
)


def rows(path):
    with path.open(newline='', encoding='utf-8') as handle:
        return list(csv.DictReader(handle))


def check_one(attempt, mode):
    record = json.loads((attempt / 'attempt_record.json').read_text(encoding='utf-8'))
    checksums = attempt / 'SHA256SUMS'
    listed = set()
    for line in checksums.read_text(encoding='utf-8').splitlines():
        digest, separator, relative = line.partition('  ')
        path = attempt / relative
        if not separator or not path.is_file() or sha256_file(path) != digest:
            raise RuntimeError(f'Control checksum mismatch: {path}')
        listed.add(relative)
    actual = {str(path.relative_to(attempt)) for path in attempt.rglob('*')
              if path.is_file() and path != checksums}
    if listed != actual:
        raise RuntimeError(f'Control checksum manifest incomplete: {attempt}')
    meta = json.loads((attempt / 'control_injection.json').read_text(encoding='utf-8'))
    run_dir = attempt / meta['run_id']
    traces = rows(run_dir / 'causal_trace.csv')
    events = rows(run_dir / 'block_events.csv')
    block = meta['parent_block_id']
    event = meta['event_id']
    frontier = meta['frontier_id']
    goal = meta['goal_uuid']
    membership = any(row.get('block_id') == block and row.get('event_id') == event
                     and row.get('frontier_id') == frontier for row in events)
    relevant = [row for row in traces if row.get('robot_id') == 'tb2' and (
        row.get('block_id') in {block, meta['child_block_id']}
        or row.get('parent_block_id') == block
        or row.get('goal_uuid') == goal)]
    relevant.sort(key=lambda row: int(row.get('monotonic_ns') or 0))
    sequence = []
    cursor = 0
    for stage in STAGES:
        item = next((row for row in relevant
                     if row.get('stage') == stage
                     and int(row.get('monotonic_ns') or 0) > cursor
                     and (stage not in {'CANCEL_REQUESTED', 'CANCEL_ACKNOWLEDGED',
                                        'GOAL_RESULT'} or row.get('goal_uuid') == goal)
                     and (stage not in {'REPLAYED', 'REDUCER_APPLIED',
                                        'SNAPSHOT_PUBLISHED', 'SNAPSHOT_RECEIVED',
                                        'CANCEL_REQUESTED', 'CANCEL_ACKNOWLEDGED'}
                          or row.get('event_id') == event)
                     and (stage not in {'REPLAYED', 'REDUCER_APPLIED',
                                        'SNAPSHOT_PUBLISHED', 'SNAPSHOT_RECEIVED',
                                        'CANCEL_REQUESTED', 'CANCEL_ACKNOWLEDGED'}
                          or row.get('frontier_id') == frontier)), None)
        if item is None:
            break
        sequence.append(item)
        cursor = int(item['monotonic_ns'])
    cancelled = any(row.get('stage') == 'CANCEL_ACKNOWLEDGED'
                    and row.get('goal_uuid') == goal
                    and row.get('block_id') == block
                    and row.get('event_id') == event for row in relevant)
    if mode == 'recovered':
        valid = record['status'] == 'valid_outcome' and membership \
            and len(sequence) == len(STAGES) and cancelled \
            and sequence[-1].get('nav_status') == '5'
    else:
        valid = record['status'] == 'valid_outcome' and membership \
            and [row['stage'] for row in sequence] == [
            'MISSING_DETECTED', 'REQUESTED'] and not any(row.get('stage') in {
            'RECEIVED', 'RECOVERED', 'REPLAYED', 'REDUCER_APPLIED',
        } and row.get('block_id') == block for row in relevant) and not cancelled
    first_ns = int(sequence[0]['monotonic_ns']) if sequence else 0
    timeline = [{
        'run_id': meta['run_id'], 'attempt_id': attempt.name,
        'mode': mode, 'stage': item['stage'],
        'sim_time': item.get('sim_time', ''),
        'elapsed_ms_from_detection': (
            (int(item['monotonic_ns']) - first_ns) / 1e6 if first_ns else None),
        'block_id': item.get('block_id', ''),
        'event_id': item.get('event_id', ''),
        'frontier_id': item.get('frontier_id', ''),
        'goal_uuid': item.get('goal_uuid', ''),
        'nav_status': item.get('nav_status', ''),
    } for item in sequence]
    return {
        'run_id': meta['run_id'], 'mode': mode, 'valid': bool(valid),
        'event_in_parent_block': membership,
        'observed_ordered_stages': [row['stage'] for row in sequence],
        'cancel_ack_for_injected_event': cancelled,
        'frontier_id': frontier, 'event_id': event,
        'parent_block_id': block, 'goal_uuid': goal,
        'attempt_id': attempt.name,
        'source_sha256': record['source_sha256'],
        'container_image_id': record['container_image_id'],
        'timeline': timeline,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--control-dir', type=Path,
                        default=WORKSPACE / 'revision_round2' / 'controls')
    args = parser.parse_args()
    root = args.control_dir.resolve()
    results = []
    for map_id in ('wall_5', 'wall_7'):
        for mode in ('recovered', 'withheld'):
            run_id = f'control_{map_id}_{mode}_r2_s11_B6_N0'
            attempts = sorted((root / 'attempts' / run_id).glob('attempt_*'))
            for path in reversed(attempts):
                if path.is_dir() and (path / 'control_injection.json').exists():
                    results.append(check_one(path, mode))
                    break
    (root / 'control_verification.json').write_text(
        json.dumps(results, indent=2) + '\n', encoding='utf-8')
    timeline = [row for item in results for row in item['timeline']]
    with (root / 'control_timeline.csv').open('w', newline='', encoding='utf-8') as handle:
        fields = ('run_id', 'attempt_id', 'mode', 'stage', 'sim_time',
                  'elapsed_ms_from_detection', 'block_id', 'event_id',
                  'frontier_id', 'goal_uuid', 'nav_status')
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(timeline)
    print(json.dumps(results, indent=2))
    same_source = len({item['source_sha256'] for item in results}) == 1
    same_image = len({item['container_image_id'] for item in results}) == 1
    protocol_path = root.parent / 'frozen_benchmark' / 'protocol.json'
    matches_protocol = True
    if protocol_path.exists():
        protocol = json.loads(protocol_path.read_text(encoding='utf-8'))
        matches_protocol = bool(results) and all(
            item['source_sha256'] == protocol['source_sha256']
            and item['container_image_id'] == protocol['container_image_id']
            for item in results)
    if len(results) != 4 or not all(item['valid'] for item in results) \
            or not same_source or not same_image or not matches_protocol:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
