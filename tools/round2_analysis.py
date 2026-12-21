#!/usr/bin/env python3
"""Analyze every frozen Round 2 scenario from immutable attempt directories.

The program never substitutes an outcome-selected rerun. Invalid attempts are
retained in the audit, and only a later attempt after a declared infrastructure
failure can represent the same scenario.
"""

from __future__ import annotations

import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path
import random
import statistics
import sys

from round2_frozen_runner import config_mismatches, matrix, read_protocol, sha256_file

WORKSPACE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WORKSPACE / 'src' / 'fl-dag' / 'fl_dag_bringup'))
from fl_dag_bringup.benchmark_analysis import (  # noqa: E402
    _confirmed_causal_corrections, _recovery_opportunities, analyze_run,
)


def number(row, key, default=0.0):
    try:
        return float(row.get(key, default) or default)
    except (ValueError, TypeError):
        return default


def median(rows, key):
    values = [number(row, key, math.nan) for row in rows]
    values = [value for value in values if math.isfinite(value)]
    return statistics.median(values) if values else None


def trace_counts(run_dir):
    path = run_dir / 'decision_traces.csv'
    if not path.is_file():
        return {}
    with path.open(newline='', encoding='utf-8') as handle:
        traces = list(csv.DictReader(handle))
    return {
        'trace_candidate_rows': len(traces),
        'trace_selected_candidates': sum(row.get('selected') == '1' for row in traces),
        'trace_terminal_or_stale_exclusions': sum(
            row.get('reason') == 'terminal_or_stale_after_replay' for row in traces),
        'trace_other_exclusions': sum(
            row.get('reason', '').startswith(('excluded_', 'rejected_')) for row in traces),
    }


def percentile(values, p):
    values = sorted(value for value in values if math.isfinite(value))
    return values[math.ceil(p * len(values)) - 1] if values else None


def write_csv(path, rows):
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with path.open('w', newline='', encoding='utf-8') as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def verify_attempt_checksums(attempt):
    manifest = attempt / 'SHA256SUMS'
    if not manifest.is_file():
        raise RuntimeError(f'Missing checksum manifest: {attempt}')
    listed = set()
    for line in manifest.read_text(encoding='utf-8').splitlines():
        digest, separator, relative = line.partition('  ')
        if not separator or len(digest) != 64 or not relative:
            raise RuntimeError(f'Malformed checksum line: {manifest}')
        path = attempt / relative
        if not path.is_file() or sha256_file(path) != digest:
            raise RuntimeError(f'Checksum mismatch: {path}')
        listed.add(relative)
    actual = {str(path.relative_to(attempt)) for path in attempt.rglob('*')
              if path.is_file() and path != manifest}
    if listed != actual:
        raise RuntimeError(f'Unlisted or absent files in {attempt}: {sorted(actual ^ listed)}')


def load_runs(root):
    protocol = read_protocol(root)
    if protocol['scenarios'] != matrix():
        raise RuntimeError('Scenario matrix differs from frozen protocol')
    selected = {}
    audit = []
    event_rows = []
    for scenario in matrix():
        run_id = scenario['run_id']
        parent = root / 'attempts' / run_id
        attempts = sorted(parent.glob('attempt_*')) if parent.is_dir() else []
        records = []
        for attempt in attempts:
            record_path = attempt / 'attempt_record.json'
            if not record_path.exists():
                audit.append({'run_id': run_id, 'attempt_id': attempt.name,
                              'status': 'incomplete_attempt', 'reason': 'missing_attempt_record'})
                continue
            record = json.loads(record_path.read_text(encoding='utf-8'))
            verify_attempt_checksums(attempt)
            if record.get('run_id') != run_id or record.get('attempt_id') != attempt.name:
                raise RuntimeError(f'Attempt identity mismatch: {attempt}')
            if (record.get('source_sha256') != protocol['source_sha256']
                    or record.get('container_image_id') != protocol['container_image_id']):
                raise RuntimeError(f'Attempt source or image differs from protocol: {attempt}')
            audit.append({
                'run_id': run_id, 'attempt_id': attempt.name,
                'status': record['status'], 'reason': '|'.join(record['validation_errors']),
                'stop_reason': record.get('stop_reason', ''),
            })
            records.append((attempt, record))
        valid = [(attempt, record) for attempt, record in records
                 if record['status'] == 'valid_outcome']
        if len(valid) > 1:
            raise RuntimeError(f'Multiple valid outcomes for {run_id}; inspect attempts')
        if not valid:
            continue
        attempt, record = valid[0]
        for earlier, previous in records:
            if earlier.name >= attempt.name:
                continue
            if previous['status'] != 'infrastructure_failure':
                raise RuntimeError(f'Outcome-selected rerun found: {run_id}')
        run_dir = attempt / run_id
        config, result, metrics, errors = analyze_run(run_dir)
        if errors or config.get('run_id') != run_id or record['run_id'] != run_id:
            raise RuntimeError(f'Invalid selected attempt {attempt}: {errors}')
        if config.get('attempt_id') != attempt.name:
            raise RuntimeError(f'Attempt identity mismatch: {attempt}')
        mismatches = config_mismatches(config, scenario, protocol, attempt.name)
        if mismatches:
            raise RuntimeError(f'Config mismatch {mismatches}: {attempt}')
        row = {**scenario, **metrics}
        row.update(trace_counts(run_dir))
        row['attempt_id'] = attempt.name
        row['stop_reason'] = result['stop_reason']
        row['success'] = int(bool(result.get('success')))
        row['exploration_success'] = int(bool(result.get('exploration_success')))
        row['return_success'] = int(bool(result.get('return_success')))
        row['final_coverage_ratio'] = number(result, 'final_coverage_ratio')
        selected[run_id] = row
        if scenario['stage'] == 'main':
            opportunities = _recovery_opportunities(
                run_dir, float(result.get('duration', 0.0) or 0.0))
            details = _confirmed_causal_corrections(run_dir, opportunities)[-1]
            by_index = {item['opportunity_index']: item for item in details}
            for index, (robot, frontier, block, event, recovered_time) in enumerate(opportunities):
                event_rows.append({
                    'run_id': run_id, 'attempt_id': attempt.name,
                    'method': scenario['method'], 'map_id': scenario['map_id'],
                    'team': scenario['team'], 'profile': scenario['profile'],
                    'seed': scenario['seed'], 'robot_id': robot,
                    'frontier_id': frontier, 'block_id': block,
                    'event_id': event, 'recovered_sim_time': recovered_time,
                    'confirmed': int(index in by_index),
                    **(by_index.get(index) or {}),
                })
    return selected, audit, event_rows


def all_run_table(rows, group_keys):
    groups = defaultdict(list)
    for row in rows:
        groups[tuple(row[key] for key in group_keys)].append(row)
    output = []
    for key, items in sorted(groups.items()):
        total = len(items)
        output.append({
            **dict(zip(group_keys, key)), 'n_all': total,
            'coverage_reached': sum(item['stop_reason'] == 'coverage_reached' for item in items),
            'success': sum(item['success'] for item in items),
            'navigation_deadlock': sum(item['stop_reason'] == 'navigation_deadlock' for item in items),
            'timeout': sum(item['stop_reason'] == 'timeout' for item in items),
            'other_stop': sum(item['stop_reason'] not in {'coverage_reached', 'navigation_deadlock', 'timeout'} for item in items),
            'coverage_rate': sum(item['stop_reason'] == 'coverage_reached' for item in items) / total,
            'success_rate': sum(item['success'] for item in items) / total,
            'median_final_coverage': median(items, 'final_coverage_ratio'),
            'median_navigation_failures_all': median(items, 'navigation_failures'),
            'median_stall_events_all': median(items, 'stall_event_count'),
        })
    return output


def conditional_table(rows, keys):
    groups = defaultdict(list)
    for row in rows:
        groups[tuple(row[key] for key in keys)].append(row)
    fields = (
        'sync_fsdr', 'sync_comparable_states', 'sync_disagree_states',
        'bandwidth_per_robot', 'total_pose_bytes', 'total_dag_bytes',
        'team_distance', 'selector_decisions', 'navigation_failures',
        'duplicate_count', 'stale_navigation_count',
        'recovery_invalidation_opportunities', 'valid_recovery_corrections',
        'recovery_opportunities_without_correction',
        'correction_latency_median_s', 'correction_latency_p95_s',
        'replay_to_cancel_request_median_s',
        'replay_to_cancel_ack_median_s', 'replay_to_cancel_ack_p95_s',
        'trace_candidate_rows', 'trace_selected_candidates',
        'trace_terminal_or_stale_exclusions', 'trace_other_exclusions',
    )
    output = []
    for key, items in sorted(groups.items()):
        completed = [row for row in items if row['stop_reason'] == 'coverage_reached']
        comparable = sum(number(row, 'sync_comparable_states') for row in items)
        disagree = sum(number(row, 'sync_disagree_states') for row in items)
        line = {**dict(zip(keys, key)), 'n_all': len(items),
                'n_completed': len(completed),
                'fsdr_comparable_states_all': int(comparable),
                'fsdr_disagree_states_all': int(disagree),
                'fsdr_pooled_all_defined': disagree / comparable if comparable else None,
                'fsdr_defined_runs': sum(number(row, 'sync_fsdr_defined') > 0 for row in items)}
        line.update({f'{field}_median_completed': median(completed, field)
                     for field in fields})
        line['correction_opportunities_all'] = int(sum(
            number(row, 'recovery_invalidation_opportunities') for row in items))
        line['confirmed_corrections_all'] = int(sum(
            number(row, 'valid_recovery_corrections') for row in items))
        line['correction_rate_all_opportunities'] = (
            line['confirmed_corrections_all'] / line['correction_opportunities_all']
            if line['correction_opportunities_all'] else None)
        output.append(line)
    return output


def paired_contrasts(selected):
    out = []
    for row in matrix():
        if row['stage'] != 'main' or row['method'] != 'B6':
            continue
        b6 = selected.get(row['run_id'])
        b1_id = row['run_id'].replace('_B6_', '_B1_')
        b1 = selected.get(b1_id)
        cresr_id = row['run_id'].replace('_B6_', '_CRESR_P_')
        cresr = selected.get(cresr_id)
        for comparator, other in (('B1', b1), ('CRESR_P', cresr)):
            if b6 is None or other is None:
                continue
            out.append({
                'map_id': row['map_id'], 'team': row['team'],
                'profile': row['profile'], 'seed': row['seed'],
                'comparator': comparator,
                'b6_success': b6['success'], 'comparator_success': other['success'],
                'success_difference': b6['success'] - other['success'],
                'b6_coverage_reached': int(b6['stop_reason'] == 'coverage_reached'),
                'comparator_coverage_reached': int(other['stop_reason'] == 'coverage_reached'),
                'coverage_difference': int(b6['stop_reason'] == 'coverage_reached') - int(other['stop_reason'] == 'coverage_reached'),
                'both_completed': int(b6['stop_reason'] == other['stop_reason'] == 'coverage_reached'),
                'bandwidth_difference_if_both_completed': (
                    number(b6, 'bandwidth_per_robot') - number(other, 'bandwidth_per_robot')
                    if b6['stop_reason'] == other['stop_reason'] == 'coverage_reached' else None),
                'fsdr_difference_if_both_defined_completed': (
                    number(b6, 'sync_fsdr') - number(other, 'sync_fsdr')
                    if b6['stop_reason'] == other['stop_reason'] == 'coverage_reached'
                    and number(b6, 'sync_fsdr_defined') > 0
                    and number(other, 'sync_fsdr_defined') > 0 else None),
            })
    return out


def sensitivity_contrasts(selected):
    out = []
    for row in matrix():
        if row['stage'] != 'sensitivity':
            continue
        varied = selected.get(row['run_id'])
        base_id = row['run_id'].split('_S_')[0]
        base = selected.get(base_id)
        if varied is None or base is None:
            continue
        out.append({
            'map_id': row['map_id'], 'team': row['team'],
            'profile': row['profile'], 'seed': row['seed'],
            'variant': row['variant'],
            'base_success': base['success'], 'variant_success': varied['success'],
            'success_difference': varied['success'] - base['success'],
            'base_coverage': number(base, 'final_coverage_ratio'),
            'variant_coverage': number(varied, 'final_coverage_ratio'),
            'coverage_difference': number(varied, 'final_coverage_ratio') - number(base, 'final_coverage_ratio'),
            'base_bandwidth_if_both_completed': (
                number(base, 'bandwidth_per_robot')
                if base['stop_reason'] == varied['stop_reason'] == 'coverage_reached' else None),
            'variant_bandwidth_if_both_completed': (
                number(varied, 'bandwidth_per_robot')
                if base['stop_reason'] == varied['stop_reason'] == 'coverage_reached' else None),
        })
    return out


def stratified_paired_summary(contrasts, group_key, metrics):
    """Seed bootstrap within each fixed map/team/network cell."""
    groups = defaultdict(list)
    for row in contrasts:
        groups[row[group_key]].append(row)
    output = []
    for group, items in sorted(groups.items()):
        strata = defaultdict(list)
        for row in items:
            strata[(row['map_id'], row['team'], row['profile'])].append(row)
        line = {group_key: group, 'n_pairs': len(items),
                'n_strata': len(strata)}
        for metric in metrics:
            values = [number(row, metric, math.nan) for row in items]
            values = [value for value in values if math.isfinite(value)]
            line[f'{metric}_mean'] = statistics.mean(values) if values else None
            if any(len(members) != 3 for members in strata.values()):
                line[f'{metric}_ci_low'] = None
                line[f'{metric}_ci_high'] = None
                continue
            rng = random.Random(f'round2:{group}:{metric}:20261117')
            bootstrap = []
            for _ in range(10000):
                sampled = []
                for members in strata.values():
                    sampled.extend(number(rng.choice(members), metric, math.nan)
                                   for _ in members)
                sampled = [value for value in sampled if math.isfinite(value)]
                if sampled:
                    bootstrap.append(statistics.mean(sampled))
            line[f'{metric}_ci_low'] = percentile(bootstrap, 0.025)
            line[f'{metric}_ci_high'] = percentile(bootstrap, 0.975)
        output.append(line)
    return output


def event_summary(events, keys, runs=()):
    groups = defaultdict(list)
    for run in runs:
        groups[tuple(run[key] for key in keys)]
    for event in events:
        groups[tuple(event[key] for key in keys)].append(event)
    output = []
    for group, items in sorted(groups.items()):
        confirmed = [item for item in items if item['confirmed']]
        line = {**dict(zip(keys, group)),
                'n_opportunities': len(items),
                'n_confirmed': len(confirmed),
                'n_without_correction': len(items) - len(confirmed),
                'correction_rate': len(confirmed) / len(items) if items else None}
        for metric in ('detection_to_recovery_s', 'recovery_to_cancel_ack_s',
                       'replay_to_cancel_request_s', 'replay_to_cancel_ack_s'):
            values = [number(item, metric, math.nan) for item in confirmed]
            values = [value for value in values if math.isfinite(value)]
            line[f'{metric}_n'] = len(values)
            line[f'{metric}_median'] = statistics.median(values) if values else None
            line[f'{metric}_p95'] = percentile(values, 0.95)
        line['n_with_new_goal'] = sum(number(item, 'new_goal_after_cancel') > 0
                                      for item in confirmed)
        output.append(line)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--benchmark-dir', type=Path, default=WORKSPACE / 'revision_round2' / 'frozen_benchmark')
    parser.add_argument('--report-dir', type=Path)
    args = parser.parse_args()
    root = args.benchmark_dir.resolve()
    report = (args.report_dir or root / 'analysis').resolve()
    report.mkdir(parents=True, exist_ok=True)
    selected, audit, event_rows = load_runs(root)
    rows = list(selected.values())
    main_rows = [row for row in rows if row['stage'] == 'main']
    sensitivity_rows = [row for row in rows if row['stage'] == 'sensitivity']
    write_csv(report / 'attempt_audit.csv', audit)
    write_csv(report / 'per_run_metrics.csv', rows)
    write_csv(report / 'correction_event_evidence.csv', event_rows)
    write_csv(report / 'correction_event_summary_method.csv',
              event_summary(event_rows, ('method',), main_rows))
    write_csv(report / 'correction_event_summary_network.csv',
              event_summary(event_rows, ('method', 'profile'), main_rows))
    for name, keys in (
        ('all_run_method.csv', ('method',)),
        ('all_run_map_team_network_method.csv', ('map_id', 'team', 'profile', 'method')),
        ('all_run_team_method.csv', ('team', 'method')),
        ('all_run_map_method.csv', ('map_id', 'method')),
        ('all_run_network_method.csv', ('profile', 'method')),
    ):
        write_csv(report / name, all_run_table(main_rows, keys))
    write_csv(report / 'conditional_method.csv', conditional_table(main_rows, ('method',)))
    write_csv(report / 'conditional_map_team_network_method.csv', conditional_table(
        main_rows, ('map_id', 'team', 'profile', 'method')))
    paired = paired_contrasts(selected)
    write_csv(report / 'paired_main.csv', paired)
    write_csv(report / 'paired_main_summary.csv', stratified_paired_summary(
        paired, 'comparator', ('success_difference', 'coverage_difference')))
    write_csv(report / 'sensitivity_per_run.csv', sensitivity_rows)
    sensitivity = sensitivity_contrasts(selected)
    write_csv(report / 'sensitivity_contrasts.csv', sensitivity)
    write_csv(report / 'sensitivity_summary.csv', stratified_paired_summary(
        sensitivity, 'variant', ('success_difference', 'coverage_difference')))
    expected = len(matrix())
    summary = {
        'expected_main': 270, 'valid_main': len(main_rows),
        'expected_sensitivity': 144, 'valid_sensitivity': len(sensitivity_rows),
        'expected_total': expected, 'valid_total': len(rows),
        'missing_run_ids': [row['run_id'] for row in matrix()
                            if row['run_id'] not in selected],
        'attempt_count': len(audit),
        'analysis_scope': 'all valid outcomes; completion and stop reasons on all runs; other medians conditional on coverage_reached where named',
    }
    (report / 'matrix_audit.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
    print(json.dumps({key: summary[key] for key in (
        'valid_main', 'valid_sensitivity', 'valid_total', 'expected_total')}, indent=2))


if __name__ == '__main__':
    main()
