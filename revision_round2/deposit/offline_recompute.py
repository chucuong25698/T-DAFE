#!/usr/bin/env python3
"""Recompute frozen analysis without requiring the original Docker image ID.

The deposited source and dependency snapshots are verified by hash. Every
attempt is still checked by the frozen analyzer against its own SHA256SUMS,
scenario configuration, source identity and recorded image identity.
"""

import argparse
import json
from pathlib import Path
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-checkout', type=Path, required=True)
    parser.add_argument('--benchmark-dir', type=Path, required=True)
    parser.add_argument('--report-dir', type=Path, required=True)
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
    sys.argv = [str(checkout / 'tools' / 'round2_analysis.py'),
                '--benchmark-dir', str(benchmark), '--report-dir', str(report)]
    analysis.main()


if __name__ == '__main__':
    main()
