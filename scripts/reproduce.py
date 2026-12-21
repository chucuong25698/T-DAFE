#!/usr/bin/env python3
"""Check the archived tests and regenerate the T-DAFE tables from Zenodo."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile

ROOT = Path(__file__).resolve().parents[1]
REVIEW = 'tdafe_round2_reviewer_v2'
RAW = 'tdafe_round2_raw_attempts_v2'
CHECKSUMS = {
    REVIEW + '.tar.gz': 'ef972857706f51dce6807bf504d01095a2aa59ed9824fcaea906cffc3db6395a',
    RAW + '.tar': '6d095e51db25be1e5b0ec02dacdfedc25624c88367226a33ce46595d8a8f3b95',
}
INPUTS = ('matrix_audit.json', 'per_run_metrics.csv', 'paired_main.csv',
          'sensitivity_contrasts.csv', 'correction_event_evidence.csv',
          'correction_event_summary_method.csv')


def verify(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    if digest.hexdigest() != CHECKSUMS[path.name]:
        raise ValueError(f'Wrong archive version or incomplete download: {path}')
    print(f'Verified SHA-256 for {path.name}', flush=True)


def run(script, *args):
    subprocess.run([sys.executable, ROOT / script, *args], check=True,
                   cwd=ROOT, stdout=subprocess.DEVNULL)


def compare(check, reference, names):
    different = [name for name in names
                 if not (check / name).is_file()
                 or (check / name).read_bytes() != (reference / name).read_bytes()]
    if different:
        raise RuntimeError(f'Missing or different output files: {different}')
    print(f'{len(names)} files match the archive byte for byte in {check}', flush=True)


def raw_replay(raw, frozen, work, report):
    bench = work / 'benchmark'
    source = work / 'source'
    shutil.copytree(frozen, bench)
    with tarfile.open(bench / 'frozen_source.tar.gz') as archive:
        archive.extractall(source, filter='data')
    count = 0
    with tarfile.open(raw, 'r:') as outer:
        for member in outer:
            name = Path(member.name)
            if not name.match('attempt_*.tar.gz'):
                continue
            destination = bench / 'attempts' / name.parent.name
            with tarfile.open(fileobj=outer.extractfile(member), mode='r|gz') as inner:
                inner.extractall(destination, filter='data')
            count += 1
            if count % 50 == 0:
                print(f'Unpacked {count}/416 attempts', flush=True)
    if count != 416:
        raise ValueError(f'Expected 416 attempts, found {count}')
    print('Checking all attempts and computing run metrics...', flush=True)
    run('revision_round2/deposit/offline_recompute.py', '--source-checkout', source,
        '--benchmark-dir', bench, '--report-dir', report)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('downloads', type=Path, help='Directory with the Zenodo archive(s)')
    parser.add_argument('--raw', action='store_true', help='Start from all 416 raw attempts')
    parser.add_argument('--output', type=Path, help='New directory for the reproduction')
    args = parser.parse_args()
    if not hasattr(tarfile, 'data_filter'):
        parser.error('Use an updated Python with tarfile.data_filter support.')
    review = args.downloads / (REVIEW + '.tar.gz')
    raw = args.downloads / (RAW + '.tar')
    verify(review)
    if args.raw:
        verify(raw)
    work = (args.output or ROOT / 'recheck' / ('raw' if args.raw else 'tables')).resolve()
    work.mkdir(parents=True, exist_ok=False)
    report = work / 'computed'
    report.mkdir()
    with tarfile.open(review) as archive:
        wanted = (f'{REVIEW}/analysis/', f'{REVIEW}/frozen/', f'{REVIEW}/controls/attempts/')
        archive.extractall(work, members=(m for m in archive if m.name.startswith(wanted)),
                           filter='data')
    reference = work / REVIEW / 'analysis'
    frozen = work / REVIEW / 'frozen'
    controls = work / 'controls'
    (work / REVIEW / 'controls').rename(controls)
    (work / 'frozen_benchmark').mkdir()
    shutil.copy2(frozen / 'protocol.json', work / 'frozen_benchmark')
    run('tools/round2_control_verify.py', '--control-dir', controls)
    print('Verified all four recovered/withheld controls', flush=True)
    if args.raw:
        raw_replay(raw, frozen, work, report)
    else:
        for name in INPUTS:
            shutil.copy2(reference / name, report)
    audit = json.loads((report / 'matrix_audit.json').read_text())
    if (audit['valid_main'], audit['valid_sensitivity'], audit['valid_total'],
            audit['attempt_count'], audit['missing_run_ids']) != (270, 144, 414, 416, []):
        raise ValueError('Incomplete benchmark')
    for script in ('paired_zero_aware', 'sensitivity_completion',
                   'b6_b1_diagnostics', 'correction_stage_latency'):
        run(f'revision_round2/analysis_addendum/{script}.py', '--report-dir', report)
    if args.raw:
        names = sorted(p.name for p in reference.glob('*.csv')) + ['matrix_audit.json']
    else:
        names = sorted(p.name for p in report.glob('*.csv') if p.name not in INPUTS)
        if len(names) != 17:
            raise RuntimeError('Incomplete set of regenerated summaries')
    compare(report, reference, names)


if __name__ == '__main__':
    main()
