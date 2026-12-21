#!/usr/bin/env python3
"""Run one nonconfirmatory Round 2 pilot with retained attempts."""

import argparse
import json
from pathlib import Path

import round2_frozen_runner as frozen


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', choices=('wall_5', 'wall_7'), required=True)
    parser.add_argument('--team', type=int, choices=range(2, 7), required=True)
    parser.add_argument('--method', choices=('B1', 'B6', 'CRESR_P'), required=True)
    parser.add_argument('--profile', choices=('N0', 'N3', 'N4'), required=True)
    parser.add_argument('--seed', type=int, default=11)
    parser.add_argument('--attempt-number', type=int, default=1)
    parser.add_argument('--ros-domain-id', type=int, default=58)
    parser.add_argument('--output-dir', type=Path,
                        default=frozen.WORKSPACE / 'revision_round2' / 'pilot')
    args = parser.parse_args()
    run_id = f'pilot_{args.map}_r{args.team}_s{args.seed}_{args.method}_{args.profile}'
    row = {
        'run_id': run_id, 'stage': 'pilot', 'map_id': args.map,
        'team': args.team, 'profile': args.profile, 'seed': args.seed,
        'method': args.method, 'variant': '', 'match_radius': 0.5,
        'max_retries': 3, 'region_sigma': 2.0,
    }
    image = 'tdafe-round2:humble-classic'
    protocol = {
        'data_schema_version': 8,
        'simulation_timeout_seconds': 300.0,
        'physics_update_rate': 2000,
        'rmw_implementation': 'rmw_cyclonedds_cpp',
        'source_sha256': frozen.source_hash(),
        'container_image': image,
        'container_image_id': frozen.image_id(image),
    }
    result = frozen.run_attempt(
        protocol, args.output_dir.resolve(), row, args.attempt_number,
        args.ros_domain_id, 4.0)
    print(json.dumps(result, indent=2, sort_keys=True), flush=True)
    return 0 if result['status'] == 'valid_outcome' else 2


if __name__ == '__main__':
    raise SystemExit(main())
