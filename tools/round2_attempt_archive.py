#!/usr/bin/env python3
"""Keep each completed attempt on a second disk and as a verified gzip tar.

The original directory is replaced by a symlink only after both full copies
pass content verification. The attempt ID, every log, and SHA256SUMS remain
available at the same path for the matrix runner and analyzer.
"""

from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import shutil
import tarfile
import time


def sha256_file(path):
    digest = hashlib.sha256()
    with path.open('rb') as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def manifest_entries(attempt):
    manifest = attempt / 'SHA256SUMS'
    if not manifest.is_file():
        raise RuntimeError(f'Missing attempt manifest: {manifest}')
    entries = {}
    for line in manifest.read_text(encoding='utf-8').splitlines():
        digest, separator, relative = line.partition('  ')
        if not separator or len(digest) != 64 or relative in entries:
            raise RuntimeError(f'Invalid attempt manifest line: {manifest}')
        bytes.fromhex(digest)
        entries[relative] = digest
    return entries


def verify_tree(attempt, entries):
    actual = {str(path.relative_to(attempt)) for path in attempt.rglob('*')
              if path.is_file() and path.name != 'SHA256SUMS'}
    if actual != set(entries):
        raise RuntimeError(f'Attempt file set differs from SHA256SUMS: {attempt}')
    for relative, digest in entries.items():
        if sha256_file(attempt / relative) != digest:
            raise RuntimeError(f'Attempt content differs from SHA256SUMS: {attempt / relative}')


def verify_tar(archive_path, attempt_name, entries, manifest_hash):
    expected = {f'{attempt_name}/{relative}': digest
                for relative, digest in entries.items()}
    expected[f'{attempt_name}/SHA256SUMS'] = manifest_hash
    observed = set()
    with tarfile.open(archive_path, 'r:gz') as archive:
        for member in archive:
            if not member.isfile():
                continue
            if member.name not in expected or member.name in observed:
                raise RuntimeError(f'Unexpected archive member: {member.name}')
            handle = archive.extractfile(member)
            if handle is None:
                raise RuntimeError(f'Cannot read archive member: {member.name}')
            digest = hashlib.sha256()
            for block in iter(lambda: handle.read(1024 * 1024), b''):
                digest.update(block)
            if digest.hexdigest() != expected[member.name]:
                raise RuntimeError(f'Archive content mismatch: {member.name}')
            observed.add(member.name)
    if observed != set(expected):
        raise RuntimeError(f'Archive file set incomplete: {archive_path}')


def archive_attempt(attempt, backup_root, compressed_root):
    attempt = Path(attempt)
    if not attempt.is_dir() or attempt.is_symlink():
        raise RuntimeError(f'Expected a raw attempt directory: {attempt}')
    attempt = attempt.resolve(strict=True)
    backup_root = Path(backup_root).resolve()
    compressed_root = Path(compressed_root).resolve()
    backup_root.mkdir(parents=True, exist_ok=True)
    compressed_root.mkdir(parents=True, exist_ok=True)
    if os.stat(backup_root).st_dev == os.stat(attempt).st_dev:
        raise RuntimeError('Raw backup must be on a different filesystem')
    if os.stat(compressed_root).st_dev != os.stat(attempt).st_dev:
        raise RuntimeError('Compressed copy must remain on the original filesystem')
    entries = manifest_entries(attempt)
    verify_tree(attempt, entries)
    manifest_hash = sha256_file(attempt / 'SHA256SUMS')
    run_id = attempt.parent.name
    backup = backup_root / 'attempts' / run_id / attempt.name
    staging = backup.with_name(backup.name + '.partial')
    archive_path = compressed_root / run_id / f'{attempt.name}.tar.gz'
    archive_temp = archive_path.with_suffix('.tar.gz.partial')
    receipt = archive_path.with_suffix('.receipt.json')
    for item in (backup, staging, archive_path, archive_temp, receipt):
        if item.exists():
            raise RuntimeError(f'Archive destination already exists: {item}')
    backup.parent.mkdir(parents=True, exist_ok=True)
    archive_path.parent.mkdir(parents=True, exist_ok=True)
    shutil.copytree(attempt, staging)
    verify_tree(staging, entries)
    if sha256_file(staging / 'SHA256SUMS') != manifest_hash:
        raise RuntimeError(f'Backup manifest differs: {staging}')
    staging.rename(backup)
    with tarfile.open(archive_temp, 'w:gz') as archive:
        archive.add(attempt, arcname=attempt.name)
    verify_tar(archive_temp, attempt.name, entries, manifest_hash)
    archive_temp.rename(archive_path)
    receipt.write_text(json.dumps({
        'run_id': run_id, 'attempt_id': attempt.name,
        'raw_backup': str(backup), 'compressed_archive': str(archive_path),
        'source_manifest_sha256': manifest_hash,
        'archive_sha256': sha256_file(archive_path),
        'verified_unix_time': time.time(),
    }, indent=2, sort_keys=True) + '\n', encoding='utf-8')
    source_path = attempt
    pending = source_path.with_name(source_path.name + '.offload_pending')
    if pending.exists():
        raise RuntimeError(f'Pending offload path exists: {pending}')
    source_path.rename(pending)
    try:
        source_path.symlink_to(backup, target_is_directory=True)
    except Exception:
        pending.rename(source_path)
        raise
    shutil.rmtree(pending)
    return json.loads(receipt.read_text(encoding='utf-8'))
