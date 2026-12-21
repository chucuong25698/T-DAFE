#!/usr/bin/env python3
"""Recompute frozen analysis without requiring the original Docker image ID.

The deposited source and dependency snapshots are verified by hash. Every
attempt is still checked by the frozen analyzer against its own SHA256SUMS,
scenario configuration, source identity and recorded image identity.
"""

import argparse
from collections import defaultdict
import json
from pathlib import Path
import sys
import tarfile
import tempfile


def stream_runs(analysis, frozen, benchmark, raw):
    """Give the unmodified analyzer one scenario directory at a time."""
    read_runs = analysis.load_runs
    rows = frozen.matrix()
    with tarfile.open(raw, 'r:') as outer, tempfile.TemporaryDirectory() as scratch:
        members = defaultdict(list)
        for member in outer:
            path = Path(member.name)
            if member.isfile() and path.match('attempt_*.tar.gz'):
                members[path.parent.name].append(member)
        if (set(members) != {row['run_id'] for row in rows}
                or sum(map(len, members.values())) != 416):
            raise ValueError('Raw archive does not cover the complete experiment grid')

        # The archived load_runs compares the entire matrix with the protocol
        # before iterating. Keep the same rows, ordering and list equality.
        class Scenarios(list):
            def __iter__(self):
                for index, row in enumerate(super().__iter__(), 1):
                    with tempfile.TemporaryDirectory(dir=scratch) as temp:
                        for member in members[row['run_id']]:
                            with tarfile.open(fileobj=outer.extractfile(member),
                                              mode='r|gz') as inner:
                                inner.extractall(temp, filter='data')
                        link = benchmark / 'attempts' / row['run_id']
                        link.symlink_to(temp, target_is_directory=True)
                        try:
                            yield row
                        finally:
                            link.unlink()
                    if index % 25 == 0 or index == len(rows):
                        print(f'Checked {index}/{len(rows)} scenarios', flush=True)

        (benchmark / 'attempts').mkdir(exist_ok=True)
        analysis.matrix = lambda: Scenarios(rows)
        try:
            return read_runs(benchmark)
        finally:
            analysis.matrix = frozen.matrix


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-checkout', type=Path, required=True)
    parser.add_argument('--benchmark-dir', type=Path, required=True)
    parser.add_argument('--report-dir', type=Path, required=True)
    parser.add_argument('--raw-tar', type=Path)
    args = parser.parse_args()
    checkout = args.source_checkout.resolve(strict=True)
    benchmark = args.benchmark_dir.resolve(strict=True)
    report = args.report_dir.resolve()
    sys.path.insert(0, str(checkout / 'tools'))

    import round2_frozen_runner as frozen  # noqa: E402
    import round2_analysis as analysis  # noqa: E402

    if frozen.WORKSPACE != checkout:
        raise RuntimeError('Analyzer imported from the wrong source checkout')

    def read_protocol_offline(root):
        protocol = json.loads((root / 'protocol.json').read_text(encoding='utf-8'))
        if protocol['source_sha256'] != frozen.source_hash():
            raise RuntimeError('Extracted frozen source tree differs from protocol')
        if (frozen.sha256_file(root / 'frozen_source.tar.gz') !=
                protocol['source_archive_sha256']):
            raise RuntimeError('Frozen source archive checksum mismatch')
        if (frozen.sha256_file(root / 'dependency_versions.txt') !=
                protocol['dependency_snapshot_sha256']):
            raise RuntimeError('Dependency snapshot checksum mismatch')
        if (protocol['scenarios'] != frozen.matrix()
                or protocol['main_count'] != 270
                or protocol['sensitivity_count'] != 144):
            raise RuntimeError('Frozen scenario matrix mismatch')
        # The original image ID cannot be inspected on a reader's machine.
        # The analyzer below still compares every attempt's recorded image ID
        # with this immutable protocol value.
        return protocol

    analysis.read_protocol = read_protocol_offline
    if args.raw_tar:
        # Bind the original loader before wrapping it to avoid recursion.
        original = analysis.load_runs
        def streamed(root):
            analysis.load_runs = original
            return stream_runs(analysis, frozen, root, args.raw_tar)
        analysis.load_runs = streamed
    sys.argv = [str(checkout / 'tools' / 'round2_analysis.py'),
                '--benchmark-dir', str(benchmark), '--report-dir', str(report)]
    analysis.main()


if __name__ == '__main__':
    main()
