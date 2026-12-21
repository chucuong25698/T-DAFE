#!/usr/bin/env python3
"""Summarize the first later goal in all four verified mechanism controls."""

import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
VERIFY = ROOT / 'control_verification.json'
OUT = ROOT / 'control_successor_goals.csv'


def read_rows(path):
    with path.open(newline='', encoding='utf-8') as handle:
        return sorted(csv.DictReader(handle), key=lambda row: int(row['monotonic_ns']))


results = json.loads(VERIFY.read_text(encoding='utf-8'))
if len(results) != 4 or not all(item['valid'] for item in results):
    raise RuntimeError('Expected four verified controls.')

summary = []
for item in results:
    run_id, attempt_id = item['run_id'], item['attempt_id']
    trace = ROOT / 'attempts' / run_id / attempt_id / run_id / 'causal_trace.csv'
    rows = read_rows(trace)
    row = {
        'run_id': run_id, 'attempt_id': attempt_id, 'mode': item['mode'],
        'robot_id': 'tb2', 'injected_frontier_id': item['frontier_id'],
        'canceled_goal_uuid': item['goal_uuid'] if item['mode'] == 'recovered' else '',
        'canceled_result_sim_time': '', 'successor_recorded': '',
        'successor_frontier_id': '', 'successor_goal_uuid': '',
        'successor_sim_time': '', 'sim_seconds_after_cancel_result': '',
        'host_seconds_after_cancel_result': '',
    }
    if item['mode'] == 'recovered':
        matches = [r for r in rows if r['stage'] == 'GOAL_RESULT'
                   and r['robot_id'] == 'tb2'
                   and r['goal_uuid'] == item['goal_uuid']
                   and r['frontier_id'] == item['frontier_id']
                   and r['nav_status'] == '5']
        if len(matches) != 1:
            raise RuntimeError(f'Expected one canceled result in {run_id}')
        canceled = matches[0]
        row['canceled_result_sim_time'] = canceled['sim_time']
        row['successor_recorded'] = 0
        successors = [r for r in rows if r['stage'] == 'GOAL_ACCEPTED'
                      and r['robot_id'] == 'tb2'
                      and r['frontier_id'] != item['frontier_id']
                      and int(r['monotonic_ns']) > int(canceled['monotonic_ns'])]
        if successors:
            successor = successors[0]
            row.update({
                'successor_recorded': 1,
                'successor_frontier_id': successor['frontier_id'],
                'successor_goal_uuid': successor['goal_uuid'],
                'successor_sim_time': successor['sim_time'],
                'sim_seconds_after_cancel_result': round(
                    float(successor['sim_time']) - float(canceled['sim_time']), 3),
                'host_seconds_after_cancel_result': round(
                    (int(successor['monotonic_ns']) -
                     int(canceled['monotonic_ns'])) / 1e9, 6),
            })
    summary.append(row)

with OUT.open('w', newline='', encoding='utf-8') as handle:
    writer = csv.DictWriter(handle, fieldnames=summary[0].keys())
    writer.writeheader()
    writer.writerows(summary)
print(OUT)
