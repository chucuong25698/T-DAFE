import argparse
import csv
import gzip
import hashlib
import itertools
import json
import os
from pathlib import Path
import re
import signal
import shutil
import subprocess
import sys
import time


STAGES = {
    'A': {
        'baselines': ['B2', 'B3', 'B6'],
        'profiles': ['N0', 'N3', 'N4'],
    },
    'B': {
        'baselines': ['B1', 'B2', 'B3', 'B4', 'B5', 'B6'],
        'profiles': ['N0', 'N2', 'N3', 'N4'],
    },
    'C': {
        'baselines': ['B1', 'B2', 'B3', 'B4', 'B5', 'B6'],
        'profiles': ['N0', 'N1', 'N2', 'N3', 'N4'],
    },
}

DATA_SCHEMA_VERSION = 8
VALID_STOP_REASONS = {
    'coverage_reached',
    'no_frontiers',
    'timeout',
    'navigation_deadlock',
    'system_error',
}
REQUIRED_CSV = [
    'causal_trace.csv',
    'assignment_consistency.csv', 'block_events.csv', 'block_metrics.csv',
    'coordination_metrics.csv', 'decision_traces.csv', 'exploration_metrics.csv',
    'frontier_divergence.csv', 'frontier_events.csv', 'frontier_matching.csv',
    'frontier_states.csv', 'graph_summary.csv', 'ground_truth_blocks.csv',
    'navigation_metrics.csv', 'network_ground_truth.csv', 'odometry_metrics.csv',
    'resource_metrics.csv', 'selector_decisions.csv', 'sync_metrics.csv',
    'sync_summary.csv', 'territory_metrics.csv', 'transmitted_blocks.csv',
    'robot_activity.csv', 'robot_stall_events.csv', 'robot_statistics.csv',
]


def _code_snapshot(workspace: Path):
    tracked = subprocess.run(
        ['git', 'diff', '--binary', 'HEAD', '--', 'src'], cwd=workspace,
        text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=False,
    ).stdout
    untracked_output = subprocess.run(
        ['git', 'ls-files', '--others', '--exclude-standard'], cwd=workspace,
        text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=False,
    ).stdout
    chunks = [tracked]
    for relative in sorted(item for item in untracked_output.splitlines() if item):
        if not relative.startswith('src/'):
            continue
        path = workspace / relative
        if not path.is_file() or path.stat().st_size > 5 * 1024 * 1024:
            continue
        chunks.append(subprocess.run(
            ['git', 'diff', '--no-index', '--binary', '/dev/null', relative],
            cwd=workspace, text=True, stdout=subprocess.PIPE,
            stderr=subprocess.PIPE, check=False,
        ).stdout)
    content = ''.join(chunks)
    digest = hashlib.sha256(content.encode('utf-8')).hexdigest()
    return content, digest


def _write_code_snapshot(args):
    content, digest = _code_snapshot(args.workspace)
    patch_path = args.output_dir / 'experiment_code.patch'
    metadata_path = args.output_dir / 'experiment_environment.json'
    if patch_path.exists():
        existing = hashlib.sha256(patch_path.read_bytes()).hexdigest()
        if existing != digest and not args.allow_code_change:
            raise RuntimeError(
                'Code snapshot differs from the dataset snapshot. Use a new output '
                'directory or pass --allow-code-change deliberately.'
            )
    patch_path.write_text(content, encoding='utf-8')
    commit = subprocess.run(
        ['git', 'rev-parse', 'HEAD'], cwd=args.workspace,
        text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=False,
    ).stdout.strip() or 'unknown'
    metadata_path.write_text(json.dumps({
        'git_commit': commit,
        'code_snapshot_sha256': digest,
        'data_schema_version': DATA_SCHEMA_VERSION,
        'rmw_implementation': args.rmw_implementation,
        'compression_enabled': args.compress,
        'physics_update_rate': args.physics_update_rate,
    }, indent=2, sort_keys=True), encoding='utf-8')
    return digest


def _csv(value: str, cast=str):
    return [cast(item.strip()) for item in value.split(',') if item.strip()]


def _run_id(map_id, robot_count, seed, baseline, profile):
    return f'{map_id}_r{robot_count}_s{seed}_{baseline}_{profile}'


RUN_ID_PATTERN = re.compile(
    r'\b(?P<map_id>wall_\d+)_r(?P<robot_count>\d+)_s(?P<seed>\d+)'
    r'_(?P<baseline>B\d+)_(?P<profile>N\d+)\b'
)


def _parse_run_id(value: str):
    match = RUN_ID_PATTERN.search(value)
    if not match:
        raise ValueError(f'Invalid run_id: {value!r}')
    return (
        match.group('map_id'),
        int(match.group('robot_count')),
        int(match.group('seed')),
        match.group('baseline'),
        match.group('profile'),
    )


def _run_list(path: Path):
    matrix = []
    seen = set()
    with path.open(encoding='utf-8') as handle:
        for line_number, raw in enumerate(handle, 1):
            line = raw.strip()
            if not line or line.startswith('#'):
                continue
            try:
                item = _parse_run_id(line)
            except ValueError as exc:
                raise ValueError(f'{path}:{line_number}: {exc}') from exc
            run_id = _run_id(*item)
            if run_id in seen:
                continue
            seen.add(run_id)
            matrix.append(item)
    return matrix


def _float_value(row: dict[str, str], key: str, default=0.0):
    try:
        return float(row.get(key) or default)
    except (TypeError, ValueError):
        return default


def _row_baseline(row: dict[str, str]):
    return row.get('baseline_id') or row.get('baseline') or _parse_run_id(row['run_id'])[3]


def _source_summary_list(path: Path, filter_name: str):
    matrix = []
    seen = set()
    with path.open(newline='', encoding='utf-8') as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            run_id = row.get('run_id') or ''
            if not run_id:
                continue
            try:
                item = _parse_run_id(run_id)
            except ValueError:
                continue
            if filter_name == 'navigation_deadlock':
                selected = row.get('stop_reason') == 'navigation_deadlock'
            elif filter_name == 'b6_critical':
                selected = _row_baseline(row) == 'B6' and int(item[2]) != 0 and (
                    row.get('stop_reason') == 'navigation_deadlock' or
                    _float_value(row, 'stalled_robot_count') > 0 or
                    _float_value(row, 'stall_event_count') > 0 or
                    (
                        row.get('stop_reason') == 'coverage_reached' and
                        row.get('return_success') == '0'
                    ) or
                    _float_value(row, 'explored_area_ratio') < 0.80 or
                    _float_value(row, 'sync_rbr') < 0.80 or
                    _float_value(row, 'sync_mpdr') < 0.80 or
                    _float_value(row, 'replay_correctness', 1.0) < 0.95 or
                    _float_value(row, 'selr') > 0.05 or
                    _float_value(row, 'territory_overlap_ratio') > 1.50 or
                    _float_value(row, 'frontier_other_territory_rate') > 0.70 or
                    _float_value(row, 'assignment_consistency_rate', 1.0) < 1.0 or
                    _float_value(row, 'bandwidth_per_robot') > 3000.0
                )
            else:
                raise ValueError(f'Unknown source summary filter: {filter_name}')
            if not selected:
                continue
            normalized = _run_id(*item)
            if normalized in seen:
                continue
            seen.add(normalized)
            matrix.append(item)
    return matrix


def _complete(run_dir: Path) -> bool:
    if not (run_dir / 'run_result.yaml').exists() or not (run_dir / 'run_summary.csv').exists():
        return False
    try:
        result = json.loads((run_dir / 'run_result.yaml').read_text(encoding='utf-8'))
        config = json.loads((run_dir / 'run_config.yaml').read_text(encoding='utf-8'))
    except (OSError, json.JSONDecodeError):
        return False
    if int(config.get('data_schema_version', 0)) < DATA_SCHEMA_VERSION:
        return False
    if result.get('stop_reason') not in VALID_STOP_REASONS:
        return False
    for filename in REQUIRED_CSV:
        path = run_dir / filename
        compressed = path.with_suffix(path.suffix + '.gz')
        if not path.exists() and not compressed.exists():
            return False
    return True


def _summary_row_complete(row: dict[str, str]) -> bool:
    try:
        schema_version = int(float(row.get('data_schema_version') or 0))
    except (TypeError, ValueError):
        return False
    return (
        bool(row.get('run_id')) and
        row.get('stop_reason') in VALID_STOP_REASONS and
        schema_version >= DATA_SCHEMA_VERSION
    )


def _complete_from_aggregate(output_dir: Path, run_id: str) -> bool:
    summary_path = output_dir / 'benchmark_summary.csv'
    try:
        with summary_path.open(newline='', encoding='utf-8') as handle:
            reader = csv.DictReader(handle)
            for row in reader:
                if row.get('run_id') == run_id and _summary_row_complete(row):
                    return True
    except OSError:
        return False
    return False


def _valid_after_attempt(args, run_dir: Path, run_id: str) -> bool:
    if _complete(run_dir):
        return True
    if args.force_rerun:
        return False
    return _complete_from_aggregate(args.output_dir, run_id)


def _archive_failed_attempt(output_dir: Path, run_dir: Path, attempt: int) -> None:
    log_path = run_dir / 'launch.log'
    if not log_path.exists():
        return
    archive_dir = output_dir / 'failed_attempts'
    archive_dir.mkdir(parents=True, exist_ok=True)
    target = archive_dir / f'{run_dir.name}_attempt{attempt}.log.gz'
    with log_path.open('rb') as source, gzip.open(target, 'wb', compresslevel=6) as sink:
        shutil.copyfileobj(source, sink)


def _compress_run(run_dir: Path) -> None:
    if not run_dir.exists():
        return
    for path in sorted(run_dir.glob('*.csv')):
        if path.name == 'run_summary.csv':
            continue
        target = path.with_suffix(path.suffix + '.gz')
        temp = target.with_suffix(target.suffix + '.tmp')
        try:
            with path.open('rb') as source, gzip.open(temp, 'wb', compresslevel=6) as sink:
                shutil.copyfileobj(source, sink)
            temp.replace(target)
            path.unlink()
        except FileNotFoundError:
            # The summary watcher may have already merged and pruned the run
            # directory. That is safe for resume, so do not crash the shard.
            try:
                temp.unlink()
            except FileNotFoundError:
                pass


def _rebuild_benchmark_summary(output_dir: Path) -> None:
    rows_by_run_id = {}
    fieldnames = []
    target = output_dir / 'benchmark_summary.csv'
    if target.exists():
        with target.open(newline='', encoding='utf-8') as handle:
            reader = csv.DictReader(handle)
            fieldnames.extend(reader.fieldnames or [])
            for row in reader:
                run_id = row.get('run_id')
                if run_id:
                    rows_by_run_id[run_id] = row
    for summary in sorted(output_dir.glob('*/run_summary.csv')):
        with summary.open(newline='', encoding='utf-8') as handle:
            reader = csv.DictReader(handle)
            for name in reader.fieldnames or []:
                if name not in fieldnames:
                    fieldnames.append(name)
            for row in reader:
                run_id = row.get('run_id') or summary.parent.name
                row['run_id'] = run_id
                rows_by_run_id[run_id] = row
    if not fieldnames:
        return
    if 'run_id' in fieldnames:
        fieldnames = ['run_id'] + [name for name in fieldnames if name != 'run_id']
    else:
        fieldnames = ['run_id'] + fieldnames
    temp = target.with_suffix('.csv.tmp')
    with temp.open('w', newline='', encoding='utf-8') as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(
            sorted(rows_by_run_id.values(), key=lambda row: row.get('run_id', ''))
        )
    temp.replace(target)


def _terminate_group(process: subprocess.Popen, grace: float = 10.0) -> None:
    if process.poll() is not None:
        return
    # Do not use SIGINT here. In long ROS 2 launch trees SIGINT can leave
    # lifecycle managers/gazebo children behind after a completed experiment,
    # which contaminates the next run and makes reruns fail spuriously.
    os.killpg(process.pid, signal.SIGTERM)
    try:
        process.wait(timeout=grace)
        return
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait(timeout=5.0)


def _wait_for_summary(run_dir: Path, seconds: float = 15.0) -> None:
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if (run_dir / 'run_summary.csv').exists():
            return
        time.sleep(0.5)


def run_one(args, item, index, total, attempt=1):
    map_id, robot_count, seed, baseline, profile = item
    run_id = _run_id(map_id, robot_count, seed, baseline, profile)
    run_dir = args.output_dir / run_id
    if args.resume and not args.force_rerun and (
        _complete(run_dir) or _complete_from_aggregate(args.output_dir, run_id)
    ):
        print(f'[{index}/{total}] SKIP {run_id}', flush=True)
        return True
    if run_dir.exists():
        _archive_failed_attempt(args.output_dir, run_dir, attempt - 1)
        shutil.rmtree(run_dir)
    run_dir.mkdir(parents=True, exist_ok=True)
    log_path = run_dir / 'launch.log'
    robots = ','.join(f'tb{i}' for i in range(1, robot_count + 1))
    command = [
        'ros2', 'launch', 'fl_dag_bringup', 'full_experiment.launch.py',
        f'robots:={robots}', f'run_id:={run_id}', f'output_dir:={args.output_dir}',
        f'map_id:={map_id}', f'baseline_id:={baseline}',
        f'network_profile:={profile}', f'seed:={seed}',
        f'timeout_seconds:={args.timeout_seconds}',
        f'coverage_threshold:={args.coverage_threshold}',
        f'enable_territory_visualizer:={str(args.visualizer).lower()}',
        'enable_map_merge:=false',
        'bridge_robot_base_tf:=false',
        f'physics_update_rate:={args.physics_update_rate}',
    ]
    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = str(args.ros_domain_id)
    env['RMW_IMPLEMENTATION'] = args.rmw_implementation
    env['TURTLEBOT3_MODEL'] = 'burger'
    env['T_DAFE_CODE_SNAPSHOT_SHA256'] = args.code_snapshot_sha256
    env['T_DAFE_GAZEBO_MASTER_URI'] = args.gazebo_master_uri
    env['GAZEBO_MASTER_URI'] = args.gazebo_master_uri
    env['T_DAFE_PHYSICS_UPDATE_RATE'] = str(args.physics_update_rate)
    if not args.rebuild_summary:
        env['T_DAFE_DISABLE_SHARED_SUMMARY'] = '1'
    print(f'[{index}/{total}] RUN  {run_id}', flush=True)
    started = time.monotonic()
    with log_path.open('w', encoding='utf-8') as log:
        process = subprocess.Popen(
            command,
            cwd=args.workspace,
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            text=True,
        )
        hard_timeout = max(args.timeout_seconds * args.wall_timeout_factor, 300.0)
        result_path = run_dir / 'run_result.yaml'
        try:
            while process.poll() is None:
                if result_path.exists():
                    _wait_for_summary(run_dir)
                    break
                if time.monotonic() - started > hard_timeout:
                    (run_dir / 'runner_error.json').write_text(json.dumps({
                        'run_id': run_id,
                        'error': 'wall_timeout',
                        'wall_duration': time.monotonic() - started,
                    }, indent=2), encoding='utf-8')
                    break
                time.sleep(2.0)
        finally:
            _terminate_group(process, grace=args.shutdown_grace_seconds)

    valid = _valid_after_attempt(args, run_dir, run_id)
    if valid and args.compress:
        _compress_run(run_dir)
    if valid and args.rebuild_summary:
        _rebuild_benchmark_summary(args.output_dir)
    status = 'DONE' if valid else 'FAIL'
    print(f'[{index}/{total}] {status} {run_id} wall={time.monotonic() - started:.1f}s', flush=True)
    time.sleep(args.cleanup_delay)
    return valid


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description='Run reproducible T-DAFE benchmark matrix.')
    parser.add_argument('--workspace', type=Path, default=Path.cwd())
    parser.add_argument('--output-dir', type=Path, default=Path('results/core_benchmark'))
    parser.add_argument('--stage', choices=sorted(STAGES), default='A')
    parser.add_argument('--maps', default='wall_5,wall_7')
    parser.add_argument('--robot-counts', default='2,3,4,5,6')
    parser.add_argument('--seeds', default='2,4,6,8,10')
    parser.add_argument('--baselines', default='')
    parser.add_argument('--profiles', default='')
    parser.add_argument(
        '--run-list',
        type=Path,
        default=None,
        help='Optional file with one run_id per line. Overrides matrix filters.',
    )
    parser.add_argument(
        '--source-summary',
        type=Path,
        default=None,
        help='Optional benchmark_summary.csv used to derive a rerun list.',
    )
    parser.add_argument(
        '--source-filter',
        choices=['navigation_deadlock', 'b6_critical'],
        default='navigation_deadlock',
        help='Filter used with --source-summary.',
    )
    parser.add_argument('--max-runs', type=int, default=0)
    parser.add_argument('--timeout-seconds', type=float, default=900.0)
    parser.add_argument('--coverage-threshold', type=float, default=0.90)
    parser.add_argument('--wall-timeout-factor', type=float, default=4.0)
    parser.add_argument('--cleanup-delay', type=float, default=5.0)
    parser.add_argument('--shutdown-grace-seconds', type=float, default=10.0)
    parser.add_argument('--ros-domain-id', type=int, default=58)
    parser.add_argument('--gazebo-master-uri', default='http://127.0.0.1:11345')
    parser.add_argument('--physics-update-rate', type=float, default=1000.0)
    parser.add_argument('--rmw-implementation', default='rmw_cyclonedds_cpp')
    parser.add_argument('--resume', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument(
        '--force-rerun',
        action='store_true',
        help='Run requested items even when they already exist in benchmark_summary.csv.',
    )
    parser.add_argument('--visualizer', action='store_true')
    parser.add_argument('--compress', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--max-attempts', type=int, default=2)
    parser.add_argument('--min-free-gb', type=float, default=10.0)
    parser.add_argument('--allow-code-change', action='store_true')
    parser.add_argument('--shard-count', type=int, default=1)
    parser.add_argument('--shard-index', type=int, default=0)
    parser.add_argument(
        '--rebuild-summary', action=argparse.BooleanOptionalAction, default=True
    )
    parser.add_argument('--dry-run', action='store_true')
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    args.workspace = args.workspace.resolve()
    args.output_dir = (args.workspace / args.output_dir).resolve() if not args.output_dir.is_absolute() else args.output_dir
    if args.source_summary is not None:
        source_summary = (
            args.workspace / args.source_summary
            if not args.source_summary.is_absolute()
            else args.source_summary
        )
        try:
            matrix = _source_summary_list(source_summary, args.source_filter)
        except (OSError, ValueError) as exc:
            print(str(exc), file=sys.stderr, flush=True)
            return 4
    elif args.run_list is not None:
        run_list = (
            args.workspace / args.run_list
            if not args.run_list.is_absolute()
            else args.run_list
        )
        try:
            matrix = _run_list(run_list)
        except (OSError, ValueError) as exc:
            print(str(exc), file=sys.stderr, flush=True)
            return 4
    else:
        stage = STAGES[args.stage]
        baselines = _csv(args.baselines) if args.baselines else stage['baselines']
        profiles = _csv(args.profiles) if args.profiles else stage['profiles']
        unknown_baselines = sorted(set(baselines) - {f'B{i}' for i in range(9)})
        unknown_profiles = sorted(set(profiles) - {f'N{i}' for i in range(5)})
        if unknown_baselines or unknown_profiles:
            print(
                f'Invalid matrix values: baselines={unknown_baselines} '
                f'profiles={unknown_profiles}',
                file=sys.stderr, flush=True,
            )
            return 4
        matrix = list(itertools.product(
            _csv(args.maps),
            _csv(args.robot_counts, int),
            _csv(args.seeds, int),
            baselines,
            profiles,
        ))
    if args.shard_count < 1 or not 0 <= args.shard_index < args.shard_count:
        print('Invalid shard index/count.', file=sys.stderr, flush=True)
        return 5
    matrix = matrix[args.shard_index::args.shard_count]
    if args.max_runs > 0:
        matrix = matrix[:args.max_runs]
    print(f'Matrix contains {len(matrix)} runs', flush=True)
    if args.dry_run:
        for item in matrix:
            print(_run_id(*item))
        return 0
    args.output_dir.mkdir(parents=True, exist_ok=True)
    try:
        args.code_snapshot_sha256 = _write_code_snapshot(args)
    except RuntimeError as exc:
        print(str(exc), file=sys.stderr, flush=True)
        return 3
    failures = 0
    for index, item in enumerate(matrix, 1):
        free_gb = shutil.disk_usage(args.output_dir).free / (1024 ** 3)
        if free_gb < args.min_free_gb:
            print(
                f'Stopping before run {index}: only {free_gb:.1f} GiB free '
                f'(minimum {args.min_free_gb:.1f} GiB).',
                flush=True,
            )
            return 2
        valid = False
        for attempt in range(1, max(1, args.max_attempts) + 1):
            valid = run_one(args, item, index, len(matrix), attempt=attempt)
            if valid:
                break
            print(
                f'[{index}/{len(matrix)}] retry {attempt}/{args.max_attempts} failed',
                flush=True,
            )
        if not valid:
            failures += 1
    print(f'Benchmark finished: total={len(matrix)} failures={failures}', flush=True)
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
