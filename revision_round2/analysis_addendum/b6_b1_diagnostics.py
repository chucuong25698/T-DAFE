#!/usr/bin/env python3
"""Paired, denominator-explicit diagnostics for the frozen B6 versus B1 runs.

This analysis does not alter the frozen benchmark or infer a causal mechanism
from associations. It refuses an incomplete matrix and keeps all 90 planned
main scenario pairs in the primary outcome table.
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
METRICS = (
    'stall_event_count',
    'stalled_robot_count',
    'navigation_failures',
    'selector_decisions',
    'trace_candidate_rows',
    'trace_selected_candidates',
    'trace_terminal_or_stale_exclusions',
    'trace_other_exclusions',
    'selector_to_first_motion_delay_s',
    'nav_goal_duration_failure_mean_s',
    'bandwidth_per_robot',
    'total_dag_bytes',
    'team_distance',
    'sync_fsdr',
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
        for block in iter(lambda: handle.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def number(row, field):
    raw = row.get(field, '')
    if raw == '':
        return None
    value = float(raw)
    if not math.isfinite(value):
        raise RuntimeError(f'Non-finite {field} in {row.get("run_id")}')
    return value


def scenario_key(row):
    return (row['map_id'], int(row['team']), row['profile'], int(row['seed']))


def gate(row):
    return int(row['stop_reason'] == 'coverage_reached')


def metric_value(row, metric):
    if metric == 'sync_fsdr' and (number(row, 'sync_comparable_states') or 0) <= 0:
        return None
    return number(row, metric)


def groups(pairs):
    output = {'all': pairs}
    for factor in ('map_id', 'team', 'profile'):
        values = sorted({str(row[factor]) for row in pairs})
        for value in values:
            output[f'{factor}={value}'] = [
                row for row in pairs if str(row[factor]) == value
            ]
    for map_id in ('wall_5', 'wall_7'):
        for team in range(2, 7):
            for profile in ('N0', 'N3', 'N4'):
                label = f'map_id={map_id}|team={team}|profile={profile}'
                output[label] = [row for row in pairs
                                 if (row['map_id'], row['team'], row['profile'])
                                 == (map_id, team, profile)]
    return output


def build(analysis, allow_main_only=False):
    audit_path = analysis / 'matrix_audit.json'
    audit = json.loads(audit_path.read_text(encoding='utf-8'))
    if allow_main_only:
        if (audit['valid_main'], audit['valid_sensitivity'],
                audit['valid_total'], len(audit['missing_run_ids'])) != (270, 0, 270, 144):
            raise RuntimeError('Main-only preflight requires exactly 270 main rows.')
    elif (audit['valid_main'], audit['valid_sensitivity'], audit['valid_total'],
          audit['missing_run_ids']) != (270, 144, 414, []):
        raise RuntimeError('Requires the complete frozen 270+144 matrix.')

    input_path = analysis / 'per_run_metrics.csv'
    raw = read_csv(input_path)
    expected_rows = 270 if allow_main_only else 414
    if len(raw) != expected_rows or len({row['run_id'] for row in raw}) != expected_rows:
        raise RuntimeError(f'Expected exactly {expected_rows} distinct run-level rows.')
    by_method = defaultdict(dict)
    for row in raw:
        if row['stage'] != 'main' or row['method'] not in ('B1', 'B6'):
            continue
        key = scenario_key(row)
        if key in by_method[row['method']]:
            raise RuntimeError(f'Duplicate scenario for {row["method"]}: {key}')
        by_method[row['method']][key] = row
    expected = {(map_id, team, profile, seed)
                for map_id in ('wall_5', 'wall_7')
                for team in range(2, 7)
                for profile in ('N0', 'N3', 'N4')
                for seed in (11, 13, 17)}
    if set(by_method['B1']) != expected or set(by_method['B6']) != expected:
        raise RuntimeError('B1 and B6 must each cover the same 90 main scenarios.')

    pairs = []
    for key in sorted(expected):
        b1, b6 = by_method['B1'][key], by_method['B6'][key]
        row = {
            'map_id': key[0], 'team': key[1], 'profile': key[2], 'seed': key[3],
            'b1_run_id': b1['run_id'], 'b6_run_id': b6['run_id'],
            'b1_attempt_id': b1['attempt_id'], 'b6_attempt_id': b6['attempt_id'],
            'b1_stop_reason': b1['stop_reason'], 'b6_stop_reason': b6['stop_reason'],
            'b1_gate': gate(b1), 'b6_gate': gate(b6),
            'gate_difference': gate(b6) - gate(b1),
            'both_gate': int(gate(b1) and gate(b6)),
            'b1_fsdr_comparable_states': number(b1, 'sync_comparable_states'),
            'b6_fsdr_comparable_states': number(b6, 'sync_comparable_states'),
            'b1_fsdr_disagree_states': number(b1, 'sync_disagree_states'),
            'b6_fsdr_disagree_states': number(b6, 'sync_disagree_states'),
        }
        for metric in METRICS:
            first, second = metric_value(b1, metric), metric_value(b6, metric)
            row[f'b1_{metric}'] = first
            row[f'b6_{metric}'] = second
            row[f'delta_{metric}'] = (second - first
                                     if first is not None and second is not None
                                     else None)
        pairs.append(row)

    write_csv(analysis / 'b6_b1_diagnostic_pairs.csv', pairs, pairs[0].keys())
    discordant = [row for row in pairs if row['gate_difference'] != 0]
    write_csv(analysis / 'b6_b1_discordant_gate_pairs.csv', discordant,
              pairs[0].keys())

    outcomes = []
    metrics = []
    for label, items in groups(pairs).items():
        if label == 'all' and len(items) != 90:
            raise RuntimeError('Expected 90 overall pairs.')
        if label.startswith('map_id=') and '|team=' in label and len(items) != 3:
            raise RuntimeError(f'Expected three seed pairs in {label}.')
        outcomes.append({
            'stratum': label, 'n_pairs': len(items),
            'b1_gate': sum(int(row['b1_gate']) for row in items),
            'b6_gate': sum(int(row['b6_gate']) for row in items),
            'b1_only_gate': sum(row['gate_difference'] == -1 for row in items),
            'b6_only_gate': sum(row['gate_difference'] == 1 for row in items),
            'both_gate': sum(int(row['both_gate']) for row in items),
            'neither_gate': sum(not row['b1_gate'] and not row['b6_gate']
                                for row in items),
            'gate_difference_pp': 100 * statistics.mean(
                int(row['gate_difference']) for row in items),
            'b1_fsdr_comparable_states': sum(
                row['b1_fsdr_comparable_states'] or 0 for row in items),
            'b6_fsdr_comparable_states': sum(
                row['b6_fsdr_comparable_states'] or 0 for row in items),
            'b1_fsdr_disagree_states': sum(
                row['b1_fsdr_disagree_states'] or 0 for row in items),
            'b6_fsdr_disagree_states': sum(
                row['b6_fsdr_disagree_states'] or 0 for row in items),
        })
        for scope, scoped in (
            ('all_run', items),
            ('both_gate', [row for row in items if row['both_gate']]),
        ):
            for metric in METRICS:
                available = [row for row in scoped
                             if row[f'delta_{metric}'] is not None]
                metrics.append({
                    'stratum': label, 'scope': scope, 'metric': metric,
                    'n_scenario_pairs': len(items), 'n_scope_pairs': len(scoped),
                    'n_defined_pairs': len(available),
                    'b1_median': (statistics.median(row[f'b1_{metric}'] for row in available)
                                  if available else ''),
                    'b6_median': (statistics.median(row[f'b6_{metric}'] for row in available)
                                  if available else ''),
                    'paired_difference_median': (
                        statistics.median(row[f'delta_{metric}'] for row in available)
                        if available else ''),
                    'paired_difference_mean': (
                        statistics.mean(row[f'delta_{metric}'] for row in available)
                        if available else ''),
                })
    write_csv(analysis / 'b6_b1_outcome_strata.csv', outcomes, outcomes[0].keys())
    write_csv(analysis / 'b6_b1_metric_strata.csv', metrics, metrics[0].keys())
    receipt = {
        'source': input_path.name,
        'source_sha256': sha256(input_path),
        'matrix_audit_sha256': sha256(audit_path),
        'scenario_pairs': len(pairs),
        'discordant_gate_pairs': len(discordant),
        'mode': 'main_only_preflight' if allow_main_only else 'full_414',
        'scope_rule': 'all_run includes every planned pair; both_gate requires both methods to reach the coverage gate',
        'interpretation_limit': 'Descriptive paired associations; no logged covariate alone identifies the cause of a completion difference.',
    }
    (analysis / 'b6_b1_diagnostics_receipt.json').write_text(
        json.dumps(receipt, indent=2) + '\n', encoding='utf-8')
    print(json.dumps(receipt, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report-dir', type=Path, default=DEFAULT_ANALYSIS)
    parser.add_argument('--allow-main-only', action='store_true',
                        help='Analyze the complete 270-run main snapshot provisionally.')
    args = parser.parse_args()
    build(args.report_dir.resolve(), allow_main_only=args.allow_main_only)
