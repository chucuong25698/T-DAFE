#!/usr/bin/env python3
"""Complete B6 event-to-cancellation latency contrasts from frozen traces.

The frozen event evidence already contains monotonic intervals for each
strictly confirmed correction. This addendum derives detection-to-request and
detection-to-ack intervals algebraically from those same stage timestamps; it
does not rematch events or alter the opportunity definition.
"""

import argparse
import csv
import hashlib
import json
import math
from collections import defaultdict
from pathlib import Path
import statistics

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_ANALYSIS = ROOT / 'frozen_benchmark' / 'final_analysis'
LATENCIES = (
    'detection_to_recovery_s',
    'detection_to_cancel_request_s',
    'detection_to_cancel_ack_s',
    'replay_to_cancel_request_s',
    'replay_to_cancel_ack_s',
    'cancel_request_to_ack_s',
)


def read_csv(path):
    with path.open(newline='', encoding='utf-8') as handle:
        return list(csv.DictReader(handle))


def write_csv(path, rows, fields):
    with path.open('w', newline='', encoding='utf-8') as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def finite(row, key):
    raw = row.get(key, '')
    if raw == '':
        raise RuntimeError(f'Missing {key}: {row.get("run_id")}')
    value = float(raw)
    if not math.isfinite(value) or value < 0:
        raise RuntimeError(f'Invalid {key}: {row.get("run_id")}')
    return value


def nonnegative(value, label, run_id):
    if value < -1e-6:
        raise RuntimeError(f'Inconsistent {label} in {run_id}: {value}')
    return max(0.0, value)


def nearest_rank_p95(values):
    return sorted(values)[math.ceil(0.95 * len(values)) - 1] if values else ''


def build(report):
    audit_path = report / 'matrix_audit.json'
    audit = json.loads(audit_path.read_text(encoding='utf-8'))
    if (audit['valid_main'], audit['valid_sensitivity'], audit['valid_total'],
            audit['missing_run_ids']) != (270, 144, 414, []):
        raise RuntimeError('Requires the complete frozen 270+144 matrix.')

    runs = read_csv(report / 'per_run_metrics.csv')
    b6_ids = {row['run_id'] for row in runs
              if row['stage'] == 'main' and row['method'] == 'B6'}
    if len(runs) != 414 or len(b6_ids) != 90:
        raise RuntimeError('Expected 414 run rows and 90 main B6 runs.')

    evidence_path = report / 'correction_event_evidence.csv'
    evidence = [row for row in read_csv(evidence_path)
                if row['method'] == 'B6']
    if any(row['run_id'] not in b6_ids for row in evidence):
        raise RuntimeError('B6 event outside the main B6 matrix.')
    # The frozen evaluator assigns opportunity_index only when the full
    # correction chain is confirmed. Unconfirmed opportunities legitimately
    # have a blank index, so identify every source event by its actual block
    # and event IDs rather than treating that blank as a duplicate.
    identifiers = [(row['run_id'], row['attempt_id'], row['block_id'],
                    row['event_id']) for row in evidence]
    if len(identifiers) != len(set(identifiers)):
        raise RuntimeError('Duplicate strict event opportunity.')
    if any(row['confirmed'] == '1' and row['opportunity_index'] == ''
           for row in evidence):
        raise RuntimeError('Confirmed correction lacks an opportunity index.')

    core = {row['method']: row for row in
            read_csv(report / 'correction_event_summary_method.csv')}
    b6_core = core.get('B6')
    confirmed = [row for row in evidence if row['confirmed'] == '1']
    if (b6_core is None
            or int(b6_core['n_opportunities']) != len(evidence)
            or int(b6_core['n_confirmed']) != len(confirmed)):
        raise RuntimeError('Strict event evidence disagrees with core B6 summary.')

    detailed = []
    for row in confirmed:
        detected_to_recovered = finite(row, 'detection_to_recovery_s')
        recovered_to_ack = finite(row, 'recovery_to_cancel_ack_s')
        replay_to_request = finite(row, 'replay_to_cancel_request_s')
        replay_to_ack = finite(row, 'replay_to_cancel_ack_s')
        request_to_ack = nonnegative(
            replay_to_ack - replay_to_request,
            'cancel_request_to_ack_s', row['run_id'])
        detected_to_ack = detected_to_recovered + recovered_to_ack
        detected_to_request = nonnegative(
            detected_to_ack - request_to_ack,
            'detection_to_cancel_request_s', row['run_id'])
        if detected_to_request > detected_to_ack + 1e-6:
            raise RuntimeError(f'Non-monotonic cancel stages: {row["run_id"]}')
        detailed.append({
            'run_id': row['run_id'], 'attempt_id': row['attempt_id'],
            'map_id': row['map_id'], 'team': row['team'],
            'profile': row['profile'], 'seed': row['seed'],
            'opportunity_index': row['opportunity_index'],
            'robot_id': row['robot_id'], 'frontier_id': row['frontier_id'],
            'block_id': row['block_id'], 'event_id': row['event_id'],
            'goal_uuid': row['goal_uuid'],
            'detection_to_recovery_s': detected_to_recovered,
            'detection_to_cancel_request_s': detected_to_request,
            'detection_to_cancel_ack_s': detected_to_ack,
            'replay_to_cancel_request_s': replay_to_request,
            'replay_to_cancel_ack_s': replay_to_ack,
            'cancel_request_to_ack_s': request_to_ack,
        })

    fields = ('run_id', 'attempt_id', 'map_id', 'team', 'profile', 'seed',
              'opportunity_index', 'robot_id', 'frontier_id', 'block_id',
              'event_id', 'goal_uuid', *LATENCIES)
    write_csv(report / 'correction_stage_latency_events.csv', detailed, fields)

    grouped_evidence = defaultdict(list)
    grouped_details = defaultdict(list)
    for row in evidence:
        for key in ('all', f'map_id={row["map_id"]}',
                    f'team={row["team"]}', f'profile={row["profile"]}'):
            grouped_evidence[key].append(row)
    for row in detailed:
        for key in ('all', f'map_id={row["map_id"]}',
                    f'team={row["team"]}', f'profile={row["profile"]}'):
            grouped_details[key].append(row)
    for key in ('all', 'map_id=wall_5', 'map_id=wall_7',
                *(f'team={team}' for team in range(2, 7)),
                'profile=N0', 'profile=N3', 'profile=N4'):
        grouped_evidence[key]

    summaries = []
    for group in sorted(grouped_evidence):
        items = grouped_evidence[group]
        corrected = grouped_details[group]
        line = {'stratum': group, 'n_opportunities': len(items),
                'n_confirmed': len(corrected),
                'n_without_correction': len(items) - len(corrected)}
        for metric in LATENCIES:
            values = [row[metric] for row in corrected]
            line[metric + '_n'] = len(values)
            line[metric + '_median'] = statistics.median(values) if values else ''
            line[metric + '_p95'] = nearest_rank_p95(values)
        summaries.append(line)
    write_csv(report / 'correction_stage_latency_summary.csv', summaries,
              summaries[0].keys())
    receipt = {
        'event_evidence_sha256': sha256(evidence_path),
        'matrix_audit_sha256': sha256(audit_path),
        'b6_opportunities': len(evidence),
        'b6_confirmed': len(detailed),
        'derivation': {
            'detection_to_cancel_ack_s':
                'detection_to_recovery_s + recovery_to_cancel_ack_s',
            'cancel_request_to_ack_s':
                'replay_to_cancel_ack_s - replay_to_cancel_request_s',
            'detection_to_cancel_request_s':
                'detection_to_cancel_ack_s - cancel_request_to_ack_s',
        },
        'percentile': 'nearest-rank P95, same convention as frozen core analysis',
    }
    (report / 'correction_stage_latency_receipt.json').write_text(
        json.dumps(receipt, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(receipt, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report-dir', type=Path, default=DEFAULT_ANALYSIS)
    args = parser.parse_args()
    build(args.report_dir.resolve())
