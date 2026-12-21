#!/usr/bin/env python3
"""All-run 90% coverage-gate contrast for the frozen B6 sensitivity matrix.

The frozen core analysis exports mission success and final-coverage contrasts
for sensitivity variants. This addendum supplies the pre-specified primary
coverage-gate completion contrast without altering any run or source code.
"""

import argparse
import csv
import hashlib
import json
import math
from collections import Counter, defaultdict
from pathlib import Path
import random
import statistics

WORKSPACE = Path(__file__).resolve().parents[2]
DEFAULT_REPORT = WORKSPACE / 'revision_round2' / 'frozen_benchmark' / 'final_analysis'
VARIANTS = ('match025', 'match075', 'retries1', 'retries5', 'sigma1', 'sigma3')
SEEDS = (11, 13, 17)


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


def percentile(values, q):
    ordered = sorted(values)
    position = (len(ordered) - 1) * q
    lower = int(position)
    upper = min(lower + 1, len(ordered) - 1)
    fraction = position - lower
    return ordered[lower] * (1 - fraction) + ordered[upper] * fraction


def key(row):
    return (row['map_id'], int(row['team']), row['profile'], int(row['seed']))


def complete(row):
    return int(row['stop_reason'] == 'coverage_reached')


def main(report):
    audit_path = report / 'matrix_audit.json'
    audit = json.loads(audit_path.read_text(encoding='utf-8'))
    if (audit['valid_main'], audit['valid_sensitivity'], audit['valid_total'],
            audit['missing_run_ids']) != (270, 144, 414, []):
        raise RuntimeError('Requires the complete frozen 270+144 matrix.')

    input_path = report / 'per_run_metrics.csv'
    raw = read_csv(input_path)
    if len(raw) != 414 or len({row['run_id'] for row in raw}) != 414:
        raise RuntimeError('Expected exactly 414 distinct run-level rows.')
    base = {}
    varied = defaultdict(dict)
    for row in raw:
        if row['method'] != 'B6':
            continue
        k = key(row)
        if row['stage'] == 'main' and k[1] in (2, 6) and k[2] in ('N3', 'N4'):
            if k in base:
                raise RuntimeError(f'Duplicate B6 base scenario: {k}')
            base[k] = row
        elif row['stage'] == 'sensitivity':
            variant = row['variant']
            if variant not in VARIANTS or k in varied[variant]:
                raise RuntimeError(f'Unexpected/duplicate sensitivity row: {variant}, {k}')
            varied[variant][k] = row

    if len(base) != 24 or any(len(varied[v]) != 24 for v in VARIANTS):
        raise RuntimeError('Expected 24 base and 24 rows per variant.')
    expected_keys = {
        (map_id, team, profile, seed)
        for map_id in ('wall_5', 'wall_7')
        for team in (2, 6)
        for profile in ('N3', 'N4')
        for seed in SEEDS
    }
    if set(base) != expected_keys or any(set(varied[v]) != expected_keys for v in VARIANTS):
        raise RuntimeError('Sensitivity pairing does not match frozen protocol.')

    paired = []
    summary = []
    for variant in VARIANTS:
        items = []
        for k in sorted(expected_keys):
            original, modified = base[k], varied[variant][k]
            base_hit, variant_hit = complete(original), complete(modified)
            base_cov = float(original['final_coverage_ratio'])
            variant_cov = float(modified['final_coverage_ratio'])
            if not (math.isfinite(base_cov) and math.isfinite(variant_cov)):
                raise RuntimeError(f'Non-finite coverage ratio for {k}, {variant}')
            item = {
                'variant': variant, 'map_id': k[0], 'team': k[1],
                'profile': k[2], 'seed': k[3],
                'base_run_id': original['run_id'],
                'variant_run_id': modified['run_id'],
                'base_coverage_reached': base_hit,
                'variant_coverage_reached': variant_hit,
                'coverage_gate_difference': variant_hit - base_hit,
                'base_final_coverage_ratio': base_cov,
                'variant_final_coverage_ratio': variant_cov,
                'final_coverage_difference': variant_cov - base_cov,
                'base_mission_success': int(float(original['success'])),
                'variant_mission_success': int(float(modified['success'])),
            }
            paired.append(item)
            items.append(item)

        strata = defaultdict(list)
        for item in items:
            strata[(item['map_id'], item['team'], item['profile'])].append(item)
        if len(strata) != 8 or any(
                sorted(item['seed'] for item in group) != list(SEEDS)
                for group in strata.values()):
            raise RuntimeError(f'Sensitivity strata incomplete: {variant}')

        intervals = {}
        for metric in ('coverage_gate_difference', 'final_coverage_difference'):
            rng = random.Random(f'round2-sensitivity-coverage:{variant}:{metric}:20261117')
            draws = []
            for _ in range(10000):
                values = []
                for group in strata.values():
                    values.extend(rng.choice(group)[metric] for _ in group)
                draws.append(statistics.mean(values) * 100)
            intervals[metric] = (percentile(draws, 0.025), percentile(draws, 0.975))

        summary.append({
            'variant': variant,
            'n_pairs': len(items), 'n_strata': len(strata),
            'base_coverage_reached': sum(item['base_coverage_reached'] for item in items),
            'variant_coverage_reached': sum(item['variant_coverage_reached'] for item in items),
            'coverage_gate_difference_pp': statistics.mean(
                item['coverage_gate_difference'] for item in items) * 100,
            'coverage_gate_ci_low_pp': intervals['coverage_gate_difference'][0],
            'coverage_gate_ci_high_pp': intervals['coverage_gate_difference'][1],
            'base_mission_success': sum(item['base_mission_success'] for item in items),
            'variant_mission_success': sum(item['variant_mission_success'] for item in items),
            'final_coverage_difference_pp': statistics.mean(
                item['final_coverage_difference'] for item in items) * 100,
            'final_coverage_ci_low_pp': intervals['final_coverage_difference'][0],
            'final_coverage_ci_high_pp': intervals['final_coverage_difference'][1],
        })

    write_csv(report / 'sensitivity_coverage_gate_paired.csv', paired, paired[0].keys())
    write_csv(report / 'sensitivity_coverage_gate_summary.csv', summary, summary[0].keys())
    receipt = {
        'source': input_path.name,
        'source_sha256': sha256(input_path),
        'matrix_audit_sha256': sha256(audit_path),
        'pair_count': len(paired),
        'variants': dict(Counter(item['variant'] for item in paired)),
        'bootstrap': '10000 seed resamples within each fixed map-team-profile stratum',
    }
    (report / 'sensitivity_coverage_gate_receipt.json').write_text(
        json.dumps(receipt, indent=2) + '\n')
    print(json.dumps(receipt, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report-dir', type=Path, default=DEFAULT_REPORT)
    args = parser.parse_args()
    main(args.report_dir.resolve())
