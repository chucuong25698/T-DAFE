#!/usr/bin/env python3
"""Run one prespecified recovered/withheld control in Gazebo and keep all logs."""

import argparse
import json
from pathlib import Path
import subprocess
import threading
import time

import round2_frozen_runner as frozen


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', choices=('wall_5', 'wall_7'), required=True)
    parser.add_argument('--mode', choices=('recovered', 'withheld'), required=True)
    parser.add_argument('--output-dir', type=Path,
                        default=frozen.WORKSPACE / 'revision_round2' / 'controls')
    parser.add_argument('--ros-domain-id', type=int, default=61)
    parser.add_argument('--attempt-number', type=int, default=1)
    parser.add_argument('--startup-timeout', type=float, default=300.0,
                        help='Host seconds to wait for Docker to start the container')
    args = parser.parse_args()
    output = args.output_dir.resolve()
    run_id = f'control_{args.map}_{args.mode}_r2_s11_B6_N0'
    row = {
        'run_id': run_id, 'stage': 'control', 'map_id': args.map,
        'team': 2, 'profile': 'N0', 'seed': 11, 'method': 'B6',
        'variant': '', 'match_radius': 0.5,
        'max_retries': 3, 'region_sigma': 2.0,
    }
    protocol = {
        'simulation_timeout_seconds': 240.0,
        'physics_update_rate': 2000,
        'rmw_implementation': 'rmw_cyclonedds_cpp',
        'source_sha256': frozen.source_hash(),
        'container_image': 'tdafe-round2:humble-classic',
        'container_image_id': frozen.image_id('tdafe-round2:humble-classic'),
    }
    path = frozen.attempt_dir(output, row, args.attempt_number)
    _, container = frozen.launch_command(protocol, output, row, args.attempt_number, args.ros_domain_id)
    result = {}

    def run():
        try:
            result['attempt'] = frozen.run_attempt(
                protocol, output, row, args.attempt_number, args.ros_domain_id, 4.0)
        except Exception as exc:
            result['error'] = repr(exc)

    thread = threading.Thread(target=run, daemon=False)
    thread.start()
    started = time.monotonic()
    while time.monotonic() - started < args.startup_timeout:
        status = subprocess.run(
            ['docker', 'inspect', '--format', '{{.State.Running}}', container],
            text=True, capture_output=True, check=False)
        if status.returncode == 0 and status.stdout.strip() == 'true':
            break
        if not thread.is_alive():
            break
        time.sleep(0.5)
    else:
        raise RuntimeError(f'Control container did not start within {args.startup_timeout} seconds')
    if thread.is_alive():
        injection_output = path / 'control_injection.json'
        cmd = [
            'docker', 'exec', '-e', f'ROS_DOMAIN_ID={args.ros_domain_id}',
            container, 'bash', '-lc',
            'source /opt/ros/humble/setup.bash && source install/setup.bash && exec python3 "$@"',
            'bash', 'tools/round2_control_injector.py',
            '--mode', args.mode, '--run-id', run_id,
            '--output', str(injection_output), '--observation-s', '20',
        ]
        with (path / 'injector.log').open('w', encoding='utf-8') as handle:
            injected = subprocess.run(cmd, stdout=handle, stderr=subprocess.STDOUT,
                                      cwd=frozen.WORKSPACE, check=False)
        result['injector_exit_code'] = injected.returncode
    thread.join()
    print(json.dumps(result, indent=2, sort_keys=True), flush=True)
    if (result.get('error') or result.get('injector_exit_code') != 0
            or result.get('attempt', {}).get('status') != 'valid_outcome'):
        raise SystemExit(2)


if __name__ == '__main__':
    main()
