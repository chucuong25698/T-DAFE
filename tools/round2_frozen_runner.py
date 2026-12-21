#!/usr/bin/env python3
"""Run the preregistered Round 2 matrix without replacing any attempt.

The freeze command is intended only after pilot validation. Outcomes including
navigation_deadlock and simulation timeout are retained as observed results.
"""

from __future__ import annotations

import argparse
import hashlib
import itertools
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tarfile
import time


WORKSPACE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WORKSPACE / 'src' / 'fl-dag' / 'fl_dag_bringup'))
SOURCE_ROOTS = ('src/fl-dag', 'src/multi_robot', 'src/m-explore-ros2',
                'src/mapMergeForMultiRobotMapping-ROS2',
                'tools', 'revision_round2/container')
IGNORED_PARTS = {'__pycache__', '.pytest_cache', '.egg-info'}
VARIANTS = {
    'match025': {'match_radius': 0.25},
    'match075': {'match_radius': 0.75},
    'retries1': {'max_retries': 1},
    'retries5': {'max_retries': 5},
    'sigma1': {'region_sigma': 1.0},
    'sigma3': {'region_sigma': 3.0},
}


def source_files():
    for root_name in SOURCE_ROOTS:
        root = WORKSPACE / root_name
        for path in sorted(root.rglob('*')):
            if root_name == 'revision_round2/container' and path.name != 'Dockerfile':
                continue
            if path.is_file() and not any(
                part in IGNORED_PARTS or part.endswith('.egg-info')
                for part in path.relative_to(WORKSPACE).parts
            ) and path.suffix not in {'.pyc', '.pyo'}:
                yield path


def source_hash():
    digest = hashlib.sha256()
    for path in source_files():
        digest.update(str(path.relative_to(WORKSPACE)).encode() + b'\0')
        digest.update(path.read_bytes())
    return digest.hexdigest()


def matrix():
    rows = []
    for map_id, team, profile, seed, method in itertools.product(
        ('wall_5', 'wall_7'), range(2, 7), ('N0', 'N3', 'N4'),
        (11, 13, 17), ('B1', 'B6', 'CRESR_P'),
    ):
        rows.append({
            'stage': 'main', 'run_id': f'{map_id}_r{team}_s{seed}_{method}_{profile}',
            'map_id': map_id, 'team': team, 'profile': profile,
            'seed': seed, 'method': method, 'variant': '',
            'match_radius': 0.5, 'max_retries': 3, 'region_sigma': 2.0,
        })
    for map_id, team, profile, seed, variant in itertools.product(
        ('wall_5', 'wall_7'), (2, 6), ('N3', 'N4'),
        (11, 13, 17), VARIANTS,
    ):
        row = {
            'stage': 'sensitivity',
            'run_id': f'{map_id}_r{team}_s{seed}_B6_{profile}_S_{variant}',
            'map_id': map_id, 'team': team, 'profile': profile,
            'seed': seed, 'method': 'B6', 'variant': variant,
            'match_radius': 0.5, 'max_retries': 3, 'region_sigma': 2.0,
        }
        row.update(VARIANTS[variant])
        rows.append(row)
    assert len(rows) == 414 and len({row['run_id'] for row in rows}) == 414
    return rows


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open('rb') as handle:
        for part in iter(lambda: handle.read(1024 * 1024), b''):
            digest.update(part)
    return digest.hexdigest()


def atomic_json(path, value):
    temp = path.with_suffix(path.suffix + '.tmp')
    temp.write_text(json.dumps(value, indent=2, sort_keys=True) + '\n', encoding='utf-8')
    temp.replace(path)


def git_commit():
    return subprocess.check_output(
        ['git', 'rev-parse', 'HEAD'], cwd=WORKSPACE, text=True
    ).strip()


def image_id(name):
    return subprocess.check_output(
        ['docker', 'image', 'inspect', '--format', '{{.Id}}', name], text=True
    ).strip()


def dependency_snapshot(image):
    commands = (
        ('dpkg', ['dpkg-query', '-W', '-f=${Package}=${Version}\\n']),
        ('python', ['python3', '-c',
                    'import importlib.metadata as m; '
                    'print("\\n".join(sorted('
                    'f"{d.metadata.get(\'Name\')}=={d.version}" '
                    'for d in m.distributions() if d.metadata.get("Name"))))']),
    )
    sections = []
    for label, command in commands:
        output = subprocess.check_output(
            ['docker', 'run', '--rm', image, *command], text=True
        )
        sections.append(f'[{label}]\n' + '\n'.join(sorted(output.splitlines())) + '\n')
    return '\n'.join(sections)


def freeze(output, image):
    output.mkdir(parents=True, exist_ok=True)
    protocol_path = output / 'protocol.json'
    if protocol_path.exists():
        raise RuntimeError(f'Existing frozen protocol: {protocol_path}')
    rows = matrix()
    protocol = {
        'protocol_version': 1,
        'data_schema_version': 8,
        'git_commit': git_commit(),
        'source_sha256': source_hash(),
        'container_image': image,
        'container_image_id': image_id(image),
        'main_count': 270,
        'sensitivity_count': 144,
        'simulation_timeout_seconds': 300.0,
        'physics_update_rate': 2000,
        'rmw_implementation': 'rmw_cyclonedds_cpp',
        'max_infrastructure_attempts': 2,
        'attempt_storage_policy': 'verified raw copy on a second filesystem plus verified gzip tar on the original filesystem; original attempt path is retained as a symlink',
        'outcomes_never_rerun': ['coverage_reached', 'no_frontiers',
                                 'navigation_deadlock', 'timeout', 'system_error'],
        'infrastructure_retry_reasons': ['launch_crash', 'wall_timeout',
                                          'missing_run_result', 'missing_required_csv',
                                          'old_schema', 'invalid_stop_reason',
                                          'config_mismatch'],
        'scenarios': rows,
    }
    with tarfile.open(output / 'frozen_source.tar.gz', 'w:gz') as archive:
        for path in source_files():
            archive.add(path, arcname=path.relative_to(WORKSPACE))
    protocol['source_archive_sha256'] = sha256_file(output / 'frozen_source.tar.gz')
    dependencies = output / 'dependency_versions.txt'
    dependencies.write_text(dependency_snapshot(image), encoding='utf-8')
    protocol['dependency_snapshot_sha256'] = sha256_file(dependencies)
    atomic_json(protocol_path, protocol)
    protocol_path.chmod(0o444)
    (output / 'frozen_source.tar.gz').chmod(0o444)
    dependencies.chmod(0o444)
    print(f'Frozen 270 main + 144 sensitivity runs: {protocol_path}')


def read_protocol(output):
    path = output / 'protocol.json'
    protocol = json.loads(path.read_text(encoding='utf-8'))
    if protocol['source_sha256'] != source_hash():
        raise RuntimeError('Source changed after protocol freeze; use a new version.')
    if protocol['container_image_id'] != image_id(protocol['container_image']):
        raise RuntimeError('Container image differs from frozen version.')
    if sha256_file(output / 'frozen_source.tar.gz') != protocol['source_archive_sha256']:
        raise RuntimeError('Frozen source archive checksum mismatch.')
    if sha256_file(output / 'dependency_versions.txt') != protocol['dependency_snapshot_sha256']:
        raise RuntimeError('Frozen dependency snapshot checksum mismatch.')
    if protocol['scenarios'] != matrix():
        raise RuntimeError('Scenario matrix differs from frozen protocol.')
    return protocol


def attempt_dir(output, row, number):
    return output / 'attempts' / row['run_id'] / f'attempt_{number:03d}'


def attempt_status(path, run_id):
    record_path = path / 'attempt_record.json'
    if not record_path.exists():
        return None
    return json.loads(record_path.read_text(encoding='utf-8'))


def checksums(path):
    lines = []
    for item in sorted(path.rglob('*')):
        if item.is_file() and item.name != 'SHA256SUMS':
            lines.append(f'{sha256_file(item)}  {item.relative_to(path)}\n')
    (path / 'SHA256SUMS').write_text(''.join(lines), encoding='utf-8')


def config_mismatches(config, row, protocol, attempt_id):
    expected = {
        'run_id': row['run_id'], 'attempt_id': attempt_id,
        'map_id': row['map_id'], 'team_size': row['team'],
        'baseline_id': row['method'], 'network_profile': row['profile'],
        'seed': row['seed'], 'match_radius': row['match_radius'],
        'max_retries': row['max_retries'], 'region_sigma': row['region_sigma'],
        'code_snapshot_sha256': protocol['source_sha256'],
        'data_schema_version': protocol.get('data_schema_version', 8),
        'physics_update_rate': str(protocol['physics_update_rate']),
        'rmw_implementation': protocol['rmw_implementation'],
    }
    return [key for key, value in expected.items()
            if str(config.get(key)) != str(value)]


def launch_command(protocol, output, row, number, domain):
    path = attempt_dir(output, row, number)
    robots = ','.join(f'tb{index}' for index in range(1, row['team'] + 1))
    args = [
        'ros2', 'launch', 'fl_dag_bringup', 'full_experiment.launch.py',
        f'run_id:={row["run_id"]}', f'attempt_id:=attempt_{number:03d}',
        f'output_dir:={path}', f'map_id:={row["map_id"]}',
        f'robots:={robots}', f'baseline_id:={row["method"]}',
        f'network_profile:={row["profile"]}', f'seed:={row["seed"]}',
        f'match_radius:={row["match_radius"]}',
        f'max_retries:={row["max_retries"]}',
        f'region_sigma:={row["region_sigma"]}',
        f'timeout_seconds:={protocol["simulation_timeout_seconds"]}',
        'enable_map_merge:=false', 'bridge_robot_base_tf:=true',
        f'physics_update_rate:={protocol["physics_update_rate"]}', 'gui:=false',
    ]
    container_name = f'tdafe-r2-{hashlib.sha256(row["run_id"].encode()).hexdigest()[:12]}-a{number}'
    command = [
        'docker', 'run', '--rm', '--name', container_name,
        '--network', 'host', '--ipc', 'host',
        '--user', f'{os.getuid()}:{os.getgid()}',
        '-e', 'HOME=/tmp', '-e', f'ROS_DOMAIN_ID={domain}',
        '-e', 'TURTLEBOT3_MODEL=burger',
        '-e', 'GAZEBO_MODEL_DATABASE_URI=',
        '-e', 'GAZEBO_MODEL_PATH=/usr/share/gazebo-11/models',
        '-e', f'RMW_IMPLEMENTATION={protocol["rmw_implementation"]}',
        '-e', f'T_DAFE_PHYSICS_UPDATE_RATE={protocol["physics_update_rate"]}',
        '-e', 'T_DAFE_DISABLE_SHARED_SUMMARY=1',
        '-e', f'T_DAFE_CODE_SNAPSHOT_SHA256={protocol["source_sha256"]}',
        '-v', f'{WORKSPACE}:{WORKSPACE}',
        '-v', '/etc/passwd:/etc/passwd:ro',
        '-v', '/etc/group:/etc/group:ro',
        '-w', str(WORKSPACE),
        protocol['container_image'],
        'bash', '-lc',
        'source /opt/ros/humble/setup.bash && source install/setup.bash && exec "$@"',
        'bash', *args,
    ]
    return command, container_name


def run_attempt(protocol, output, row, number, domain, wall_timeout_factor):
    from fl_dag_bringup.benchmark_analysis import validate_run

    path = attempt_dir(output, row, number)
    if path.exists():
        raise RuntimeError(f'Attempt already exists, refusing overwrite: {path}')
    path.mkdir(parents=True)
    command, container_name = launch_command(protocol, output, row, number, domain)
    atomic_json(path / 'command.json', command)
    started = time.monotonic()
    result_path = path / row['run_id'] / 'run_result.yaml'
    summary_path = path / row['run_id'] / 'run_summary.csv'
    timed_out = False
    stopped_after_result = False
    with (path / 'launcher.log').open('w', encoding='utf-8') as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   cwd=WORKSPACE, start_new_session=True)
        try:
            while process.poll() is None:
                if result_path.exists() and summary_path.exists():
                    time.sleep(3.0)
                    stopped_after_result = process.poll() is None
                    break
                if time.monotonic() - started > (
                    protocol['simulation_timeout_seconds'] * wall_timeout_factor + 180.0
                ):
                    timed_out = True
                    break
                time.sleep(2.0)
        finally:
            if process.poll() is None:
                subprocess.run(['docker', 'stop', '-t', '10', container_name],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                               check=False)
                try:
                    process.wait(timeout=30.0)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=10.0)
    run_dir = path / row['run_id']
    config, result, errors = validate_run(run_dir)
    mismatches = config_mismatches(config, row, protocol, f'attempt_{number:03d}')
    if mismatches:
        errors.append('config_mismatch:' + ','.join(mismatches))
    if timed_out:
        errors.append('wall_timeout')
    if not result_path.exists():
        errors.append('missing_run_result')
    record = {
        'run_id': row['run_id'], 'attempt_id': f'attempt_{number:03d}',
        'stage': row['stage'], 'status': 'valid_outcome' if not errors else 'infrastructure_failure',
        'stop_reason': result.get('stop_reason'), 'success': result.get('success'),
        'validation_errors': sorted(set(errors)),
        'wall_seconds': time.monotonic() - started,
        'source_sha256': protocol['source_sha256'],
        'container_image_id': protocol['container_image_id'],
        'exit_code': process.returncode,
        'container_stopped_after_result': stopped_after_result,
    }
    atomic_json(path / 'attempt_record.json', record)
    checksums(path)
    return record


def run_matrix(protocol, output, stage, pilot_run, domain, shard_count,
               shard_index, wall_timeout_factor, backup_dir):
    from fl_dag_bringup.benchmark_analysis import validate_run
    from round2_attempt_archive import archive_attempt

    backup_dir.mkdir(parents=True, exist_ok=True)
    if os.stat(backup_dir).st_dev == os.stat(output).st_dev:
        raise RuntimeError('The raw-attempt backup must be on a second filesystem.')
    if shutil.disk_usage(backup_dir).free < 10 * 1024 ** 3:
        raise RuntimeError('The raw-attempt backup has less than 10 GiB free.')
    compressed_dir = output / 'compressed_attempts'

    if not pilot_run.is_dir():
        raise RuntimeError('A validated pilot run directory is required before frozen runs.')
    _, _, pilot_errors = validate_run(pilot_run)
    if pilot_errors:
        raise RuntimeError(f'Pilot failed required data checks: {pilot_errors}')
    pilot_bytes = sum(item.stat().st_size for item in pilot_run.rglob('*') if item.is_file())
    if pilot_bytes <= 0:
        raise RuntimeError('Pilot artifact has no data.')
    if shard_count not in (1, 2) or not 0 <= shard_index < shard_count:
        raise RuntimeError('Only one or two shards are allowed.')
    rows = [row for row in protocol['scenarios'] if row['stage'] == stage]
    rows = rows[shard_index::shard_count]
    for index, row in enumerate(rows, 1):
        attempts = [attempt_dir(output, row, number)
                    for number in range(1, protocol['max_infrastructure_attempts'] + 1)]
        for path in attempts:
            if path.is_symlink() and not path.exists():
                raise RuntimeError(f'Archived attempt target unavailable: {path}')
            if path.is_dir() and not path.is_symlink():
                if attempt_status(path, row['run_id']) is None:
                    raise RuntimeError(f'Incomplete attempt requires manual audit: {path}')
                archive_attempt(path, backup_dir, compressed_dir)
        if any((attempt_status(path, row['run_id']) or {}).get('status') == 'valid_outcome'
               for path in attempts):
            print(f'[{index}/{len(rows)}] KEEP {row["run_id"]}', flush=True)
            continue
        for number, path in enumerate(attempts, 1):
            if path.exists():
                if attempt_status(path, row['run_id']) is None:
                    raise RuntimeError(f'Incomplete attempt requires manual audit: {path}')
                continue
            remaining = sum(
                not any((attempt_status(attempt_dir(output, item, n), item['run_id']) or {})
                        .get('status') == 'valid_outcome'
                        for n in range(1, protocol['max_infrastructure_attempts'] + 1))
                for item in rows[index - 1:]
            )
            required_bytes = max(5 * 1024 ** 3, int(pilot_bytes * remaining * 1.5))
            free = shutil.disk_usage(output).free
            if free < required_bytes:
                raise RuntimeError(
                    f'Insufficient disk: free={free / 1024**3:.1f} GiB, '
                    f'pilot-based reserve={required_bytes / 1024**3:.1f} GiB'
                )
            print(f'[{index}/{len(rows)}] RUN {row["run_id"]} attempt_{number:03d}', flush=True)
            record = run_attempt(
                protocol, output, row, number, domain, wall_timeout_factor
            )
            archive_attempt(path, backup_dir, compressed_dir)
            print(f'[{index}/{len(rows)}] {record["status"]}: '
                  f'{record["stop_reason"]} {record["validation_errors"]}', flush=True)
            if record['status'] == 'valid_outcome':
                break


def status(protocol, output):
    for stage in ('main', 'sensitivity'):
        rows = [row for row in protocol['scenarios'] if row['stage'] == stage]
        valid = failed = 0
        for row in rows:
            records = [attempt_status(attempt_dir(output, row, n), row['run_id'])
                       for n in range(1, protocol['max_infrastructure_attempts'] + 1)]
            valid += any(record and record['status'] == 'valid_outcome' for record in records)
            failed += any(record and record['status'] == 'infrastructure_failure'
                          for record in records) and not any(
                record and record['status'] == 'valid_outcome' for record in records
            )
        print(f'{stage}: valid={valid}/{len(rows)}, infrastructure_failed={failed}')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=('matrix', 'freeze', 'run', 'status'))
    parser.add_argument('--output-dir', type=Path,
                        default=WORKSPACE / 'revision_round2' / 'frozen_benchmark')
    parser.add_argument('--container-image', default='tdafe-round2:humble-classic')
    parser.add_argument('--stage', choices=('main', 'sensitivity'), default='main')
    parser.add_argument('--pilot-run', type=Path)
    parser.add_argument('--ros-domain-id', type=int, default=58)
    parser.add_argument('--shard-count', type=int, default=1)
    parser.add_argument('--shard-index', type=int, default=0)
    parser.add_argument('--wall-timeout-factor', type=float, default=4.0)
    parser.add_argument('--backup-dir', type=Path,
                        help='Directory on a different mounted filesystem for verified raw attempts')
    args = parser.parse_args(argv)
    output = args.output_dir.resolve()
    try:
        if args.command == 'matrix':
            for row in matrix():
                print(row['run_id'])
            return 0
        if args.command == 'freeze':
            freeze(output, args.container_image)
            return 0
        protocol = read_protocol(output)
        if args.command == 'status':
            status(protocol, output)
            return 0
        if args.pilot_run is None:
            raise RuntimeError('--pilot-run is required for run')
        if args.backup_dir is None:
            raise RuntimeError('--backup-dir on a second filesystem is required for run')
        run_matrix(protocol, output, args.stage, args.pilot_run.resolve(),
                   args.ros_domain_id, args.shard_count, args.shard_index,
                   args.wall_timeout_factor, args.backup_dir.resolve())
        return 0
    except (OSError, RuntimeError, ValueError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        return 2


if __name__ == '__main__':
    raise SystemExit(main())
