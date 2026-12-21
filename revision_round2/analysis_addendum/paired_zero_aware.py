#!/usr/bin/env python3
"""Correct frozen paired and median summaries that accidentally discard zeros.

The core per-run and per-pair CSVs remain unchanged. This post-freeze
analysis-only addendum retains zeros in medians, means, and bootstrap CIs.
"""

import argparse
from collections import defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path
import random
import statistics
import sys

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_REPORT = ROOT / 'frozen_benchmark' / 'final_analysis'
SEEDS = (11, 13, 17)
MAIN_COMPARATORS = ('B1', 'CRESR_P')
VARIANTS = ('match025', 'match075', 'retries1', 'retries5', 'sigma1', 'sigma3')
GROUP_TABLES = (
    ('all_run_method', ('method',)),
    ('all_run_map_team_network_method', ('map_id', 'team', 'profile', 'method')),
    ('all_run_team_method', ('team', 'method')),
    ('all_run_map_method', ('map_id', 'method')),
    ('all_run_network_method', ('profile', 'method')),
)
CONDITIONAL_TABLES = (
    ('conditional_method', ('method',)),
    ('conditional_map_team_network_method', ('map_id', 'team', 'profile', 'method')),
)
EVENT_LATENCY_FIELDS = (
    'correction_latency_median_s', 'correction_latency_p95_s',
    'replay_to_cancel_request_median_s',
    'replay_to_cancel_ack_median_s', 'replay_to_cancel_ack_p95_s',
)


def sha256(path):
    result = hashlib.sha256()
    with path.open('rb') as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b''):
            result.update(block)
    return result.hexdigest()


def read_csv(path):
    with path.open(newline='', encoding='utf-8') as handle:
        return list(csv.DictReader(handle))


def write_csv(path, rows):
    if not rows:
        raise RuntimeError(f'No rows for {path}')
    with path.open('w', newline='', encoding='utf-8') as handle:
        writer = csv.DictWriter(handle, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def percentile(values, probability):
    ordered = sorted(values)
    return ordered[math.ceil(probability * len(ordered)) - 1]


def strict_number(row, key):
    raw = row.get(key, '')
    if raw == '':
        raise RuntimeError(f'Missing paired value {key}: {row}')
    value = float(raw)
    if not math.isfinite(value):
        raise RuntimeError(f'Nonfinite paired value {key}: {row}')
    return value


def zero_aware_number(row, key, default=0.0):
    raw = row.get(key, default)
    if raw is None or raw == '':
        return default
    try:
        return float(raw)
    except (ValueError, TypeError):
        return default


def correct_group_tables(report, audit):
    source = report / 'per_run_metrics.csv'
    rows = read_csv(source)
    if len(rows) != audit['valid_total'] or len({r['run_id'] for r in rows}) != len(rows):
        raise RuntimeError('Per-run row count or identity mismatch.')
    main_rows = [row for row in rows if row['stage'] == 'main']
    if len(main_rows) != 270:
        raise RuntimeError('Expected all 270 main rows for group summaries.')
    for row in main_rows:
        row['success'] = int(row['success'])
        # The evaluator serializes an absent event latency as 0.0. Mask that
        # sentinel before taking medians, while retaining genuine zero counts
        # and genuine zero latency if a confirmed event exists.
        if int(row['valid_recovery_corrections']) == 0:
            for field in EVENT_LATENCY_FIELDS:
                row[field] = ''
        # An FSDR value is defined only when comparable states exist. A
        # defined value of zero disagreement must remain in the median.
        if int(row['sync_fsdr_defined']) == 0:
            row['sync_fsdr'] = ''
    sys.path.insert(0, str(ROOT.parent / 'tools'))
    import round2_analysis as core  # noqa: E402
    core.number = zero_aware_number
    hashes = {}
    for stem, keys in GROUP_TABLES:
        path = report / f'{stem}_zero_aware.csv'
        write_csv(path, core.all_run_table(main_rows, keys))
        hashes[path.name] = sha256(path)
    for stem, keys in CONDITIONAL_TABLES:
        path = report / f'{stem}_zero_aware.csv'
        write_csv(path, core.conditional_table(main_rows, keys))
        hashes[path.name] = sha256(path)
    return sha256(source), hashes


def summarize(rows, group_key, metrics, expected_groups, expected_keys, seed_tag):
    grouped = defaultdict(list)
    for row in rows:
        group = row[group_key]
        if group not in expected_groups:
            raise RuntimeError(f'Unexpected {group_key}: {group}')
        grouped[group].append(row)
    if set(grouped) != set(expected_groups):
        raise RuntimeError(f'Missing {group_key} group')
    result = []
    for group in expected_groups:
        items = grouped[group]
        lookup = {}
        for row in items:
            key = (row['map_id'], int(row['team']), row['profile'], int(row['seed']))
            if key in lookup:
                raise RuntimeError(f'Duplicate pair: {group}, {key}')
            lookup[key] = row
        if set(lookup) != expected_keys:
            raise RuntimeError(f'Incomplete pair matrix for {group}')
        strata = defaultdict(list)
        for key in sorted(lookup):
            strata[key[:3]].append((key[3], lookup[key]))
        if any(tuple(seed for seed, _ in group_rows) != SEEDS
               for group_rows in strata.values()):
            raise RuntimeError(f'Incomplete seed stratum: {group}')
        line = {group_key: group, 'n_pairs': len(items), 'n_strata': len(strata),
                'zero_aware': True}
        for metric in metrics:
            values = [strict_number(row, metric) for row in items]
            line[f'{metric}_mean'] = statistics.mean(values)
            rng = random.Random(f'{seed_tag}:{group}:{metric}:20261117')
            draws = []
            for _ in range(10000):
                sample = []
                for group_rows in strata.values():
                    sample.extend(strict_number(rng.choice(group_rows)[1], metric)
                                  for _ in group_rows)
                draws.append(statistics.mean(sample))
            line[f'{metric}_ci_low'] = percentile(draws, 0.025)
            line[f'{metric}_ci_high'] = percentile(draws, 0.975)
        result.append(line)
    return result


def main(report, allow_main_only):
    audit_path = report / 'matrix_audit.json'
    audit = json.loads(audit_path.read_text(encoding='utf-8'))
    if allow_main_only:
        if not (audit['valid_main'] == 270 and audit['valid_sensitivity'] == 0
                and audit['valid_total'] == 270 and len(audit['missing_run_ids']) == 144):
            raise RuntimeError('Main-only preflight requires exactly 270 main runs.')
    elif (audit['valid_main'], audit['valid_sensitivity'], audit['valid_total'],
          audit['missing_run_ids']) != (270, 144, 414, []):
        raise RuntimeError('Final correction requires the complete 414-run matrix.')

    main_path = report / 'paired_main.csv'
    main_rows = read_csv(main_path)
    expected_main = {
        (map_id, team, profile, seed)
        for map_id in ('wall_5', 'wall_7') for team in range(2, 7)
        for profile in ('N0', 'N3', 'N4') for seed in SEEDS
    }
    if len(main_rows) != 180:
        raise RuntimeError('Expected 180 main comparison rows.')
    for row in main_rows:
        for outcome, diff in (('success', 'success_difference'),
                              ('coverage_reached', 'coverage_difference')):
            b6 = strict_number(row, 'b6_' + outcome)
            other = strict_number(row, 'comparator_' + outcome)
            if b6 not in (0, 1) or other not in (0, 1) or strict_number(row, diff) != b6 - other:
                raise RuntimeError(f'Pair arithmetic mismatch: {row}')
    main_summary = summarize(main_rows, 'comparator',
                             ('success_difference', 'coverage_difference'),
                             MAIN_COMPARATORS, expected_main, 'round2')
    main_output = report / 'paired_main_summary_zero_aware.csv'
    write_csv(main_output, main_summary)
    per_run_hash, group_hashes = correct_group_tables(report, audit)

    receipt = {
        'matrix_audit_sha256': sha256(audit_path),
        'paired_main_sha256': sha256(main_path),
        'main_pair_rows': len(main_rows),
        'main_summary_sha256': sha256(main_output),
        'per_run_metrics_sha256': per_run_hash,
        'corrected_group_table_sha256': group_hashes,
        'zero_difference_rule': 'retain zero in mean and every seed-resampling draw',
        'bootstrap': '10000 draws; three seed draws within each fixed map-team-profile stratum',
        'mode': 'main_only_preflight' if allow_main_only else 'full_414',
    }
    if not allow_main_only:
        sensitivity_path = report / 'sensitivity_contrasts.csv'
        sensitivity_rows = read_csv(sensitivity_path)
        if len(sensitivity_rows) != 144:
            raise RuntimeError('Expected 144 sensitivity paired rows.')
        expected_sensitivity = {
            (map_id, team, profile, seed)
            for map_id in ('wall_5', 'wall_7') for team in (2, 6)
            for profile in ('N3', 'N4') for seed in SEEDS
        }
        for row in sensitivity_rows:
            for outcome, diff in (('success', 'success_difference'),
                                  ('coverage', 'coverage_difference')):
                base = strict_number(row, 'base_' + outcome)
                variant = strict_number(row, 'variant_' + outcome)
                if not math.isclose(strict_number(row, diff), variant - base,
                                    rel_tol=1e-12, abs_tol=1e-12):
                    raise RuntimeError(f'Sensitivity pair arithmetic mismatch: {row}')
        sensitivity_summary = summarize(
            sensitivity_rows, 'variant', ('success_difference', 'coverage_difference'),
            VARIANTS, expected_sensitivity, 'round2')
        sensitivity_output = report / 'sensitivity_summary_zero_aware.csv'
        write_csv(sensitivity_output, sensitivity_summary)
        receipt.update({
            'sensitivity_pair_rows': len(sensitivity_rows),
            'sensitivity_pairs_sha256': sha256(sensitivity_path),
            'sensitivity_summary_sha256': sha256(sensitivity_output),
        })
    receipt_path = report / 'paired_zero_aware_receipt.json'
    receipt_path.write_text(json.dumps(receipt, indent=2) + '\n', encoding='utf-8')
    print(json.dumps({'mode': receipt['mode'], 'main_pairs': len(main_rows),
                      'sensitivity_pairs': receipt.get('sensitivity_pair_rows', 0),
                      'main_summary': main_summary}, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report-dir', type=Path, default=DEFAULT_REPORT)
    parser.add_argument('--allow-main-only', action='store_true')
    args = parser.parse_args()
    main(args.report_dir.resolve(), args.allow_main_only)
