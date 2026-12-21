import json
from types import SimpleNamespace

from fl_dag_bringup.benchmark_runner import (
    DATA_SCHEMA_VERSION, REQUIRED_CSV, _complete, _run_id, _run_list,
    _source_summary_list, _summary_row_complete, _valid_after_attempt,
)


def test_complete_rejects_non_protocol_stop_reason(tmp_path):
    run_dir = tmp_path / 'run'
    run_dir.mkdir()
    (run_dir / 'run_config.yaml').write_text(json.dumps({
        'data_schema_version': DATA_SCHEMA_VERSION,
    }), encoding='utf-8')
    (run_dir / 'run_result.yaml').write_text(json.dumps({
        'stop_reason': 'robot_stalled',
    }), encoding='utf-8')
    (run_dir / 'run_summary.csv').write_text(
        'run_id,stop_reason,data_schema_version\n'
        f'run,robot_stalled,{DATA_SCHEMA_VERSION}\n',
        encoding='utf-8',
    )
    for filename in REQUIRED_CSV:
        (run_dir / filename).write_text('', encoding='utf-8')

    assert _complete(run_dir) is False


def test_summary_resume_only_accepts_protocol_stop_reason():
    invalid = {
        'run_id': 'run',
        'stop_reason': 'robot_stalled',
        'data_schema_version': str(DATA_SCHEMA_VERSION),
    }
    valid = dict(invalid, stop_reason='navigation_deadlock')

    assert _summary_row_complete(invalid) is False
    assert _summary_row_complete(valid) is True


def test_force_rerun_requires_fresh_run_directory(tmp_path):
    output_dir = tmp_path / 'out'
    output_dir.mkdir()
    run_id = 'wall_5_r2_s2_B1_N3'
    (output_dir / 'benchmark_summary.csv').write_text(
        'run_id,stop_reason,data_schema_version\n'
        f'{run_id},navigation_deadlock,{DATA_SCHEMA_VERSION}\n',
        encoding='utf-8',
    )
    run_dir = output_dir / run_id
    run_dir.mkdir()

    resume_args = SimpleNamespace(output_dir=output_dir, force_rerun=False)
    force_args = SimpleNamespace(output_dir=output_dir, force_rerun=True)

    assert _valid_after_attempt(resume_args, run_dir, run_id) is True
    assert _valid_after_attempt(force_args, run_dir, run_id) is False


def test_run_list_accepts_plain_and_markdown_run_ids(tmp_path):
    path = tmp_path / 'runs.txt'
    path.write_text(
        '# comment\n'
        'wall_5_r2_s2_B1_N3\n'
        '| `wall_7_r6_s8_B6_N1` | wall_7 |\n'
        'wall_5_r2_s2_B1_N3\n',
        encoding='utf-8',
    )

    matrix = _run_list(path)

    assert [_run_id(*item) for item in matrix] == [
        'wall_5_r2_s2_B1_N3',
        'wall_7_r6_s8_B6_N1',
    ]


def test_source_summary_filters_navigation_deadlock_and_b6_critical(tmp_path):
    path = tmp_path / 'benchmark_summary.csv'
    path.write_text(
        'run_id,baseline_id,seed,stop_reason,return_success,explored_area_ratio,'
        'sync_rbr,sync_mpdr,replay_correctness,selr,territory_overlap_ratio,'
        'frontier_other_territory_rate,assignment_consistency_rate,bandwidth_per_robot,'
        'stalled_robot_count,stall_event_count\n'
        'wall_5_r2_s2_B1_N3,B1,2,navigation_deadlock,1,0.9,1,1,1,0,0,0,1,100,1,1\n'
        'wall_7_r6_s8_B6_N1,B6,8,coverage_reached,1,0.9,1,0.5,1,0,0,0,1,100,0,0\n'
        'wall_7_r6_s0_B6_N1,B6,0,coverage_reached,1,0.1,1,1,1,0,0,0,1,100,0,0\n',
        encoding='utf-8',
    )

    deadlocks = _source_summary_list(path, 'navigation_deadlock')
    b6_critical = _source_summary_list(path, 'b6_critical')

    assert [_run_id(*item) for item in deadlocks] == ['wall_5_r2_s2_B1_N3']
    assert [_run_id(*item) for item in b6_critical] == ['wall_7_r6_s8_B6_N1']
