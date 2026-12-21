#!/usr/bin/env python3
"""Inject a known missing-parent frontier event into a live B6 control run.

Both arms use the same scenario and injection rule. Each run has its own
frontier, goal and block identifiers, which are recorded exactly. Only the
recovered arm makes its parent retrievable from the peer store.
"""

import argparse
import json
from pathlib import Path
import time
import uuid

from fl_dag.core import make_block
from fl_dag_msgs.msg import CausalTrace, DAGBlock, FrontierEntity, FrontierEvent, FrontierStateSnapshot
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy


QOS = QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE)


class ControlInjector(Node):
    def __init__(self, mode, run_id):
        super().__init__(
            'round2_control_injector',
            parameter_overrides=[Parameter('use_sim_time', value=True)],
        )
        self.mode = mode
        self.run_id = run_id
        self.snapshots = {}
        self.active_goals = {}
        self.observed = []
        self.target = None
        self.parent = None
        self.child = None
        self.injected_wall_time = None
        self.peer_insert = self.create_publisher(
            DAGBlock, '/tb1/fl_dag/store/insert', QOS)
        self.receiver_blocks = self.create_publisher(
            DAGBlock, '/tb2/fl_dag/rx/blocks', QOS)
        self.control_truth = self.create_publisher(
            DAGBlock, '/evaluation/control_blocks', QOS)
        self.create_subscription(
            FrontierStateSnapshot, '/tb2/fl_dag/frontier_states',
            self._snapshot, QOS)
        self.create_subscription(
            CausalTrace, '/tb2/fl_dag/causal_trace', self._causal, QOS)

    def _snapshot(self, msg):
        self.snapshots = {item.frontier_id: item for item in msg.frontiers}

    def _causal(self, msg):
        if msg.run_id != self.run_id or msg.robot_id != 'tb2':
            return
        if msg.stage == 'GOAL_ACCEPTED' and msg.goal_uuid:
            self.active_goals[msg.goal_uuid] = msg.frontier_id
        elif msg.stage == 'GOAL_RESULT':
            self.active_goals.pop(msg.goal_uuid, None)
        if self.target is not None and (
            msg.block_id in {self.parent.block_id, self.child.block_id}
            or msg.goal_uuid == self.target['goal_uuid']
        ):
            self.observed.append({
                'stage': msg.stage, 'robot_id': msg.robot_id,
                'sim_time': float(msg.sim_time.sec) + float(msg.sim_time.nanosec) / 1e9,
                'monotonic_ns': int(msg.monotonic_ns),
                'block_id': msg.block_id, 'event_id': msg.event_id,
                'frontier_id': msg.frontier_id,
                'goal_uuid': msg.goal_uuid, 'nav_status': msg.nav_status,
            })

    def ready_target(self):
        for goal_uuid, frontier_id in list(self.active_goals.items()):
            frontier = self.snapshots.get(frontier_id)
            if frontier is not None and not frontier.is_terminal:
                return goal_uuid, frontier
        return None

    def inject(self, goal_uuid, frontier):
        stamp = self.get_clock().now().to_msg()
        event = FrontierEvent()
        event.event_id = f'control-{uuid.uuid4()}'
        event.event_type = FrontierEvent.TYPE_COMPLETED
        event.frontier_id = frontier.frontier_id
        event.robot_id = 'tb1'
        event.timestamp = stamp
        event.parent_ids = [frontier.last_event_id] if frontier.last_event_id else []
        event.confidence = 1.0
        event.state_after_event = FrontierEntity.COMPLETED
        event.pose_x = float(frontier.pose.pose.position.x)
        event.pose_y = float(frontier.pose.pose.position.y)
        event.pose_frame_id = frontier.pose.header.frame_id
        event.local_sequence = 1_000_000_000
        round_id = int(time.monotonic_ns() % 1_000_000_000) + 1_000_000_000
        self.parent = make_block('tb1', round_id, [], [event], stamp)
        self.child = make_block(
            'tb1', round_id + 1, [self.parent.block_id], [], stamp)
        self.target = {
            'run_id': self.run_id, 'mode': self.mode,
            'receiver_robot': 'tb2', 'source_robot': 'tb1',
            'frontier_id': frontier.frontier_id, 'goal_uuid': goal_uuid,
            'event_id': event.event_id, 'parent_block_id': self.parent.block_id,
            'child_block_id': self.child.block_id,
            'event_type': int(event.event_type),
            'state_after_event': int(event.state_after_event),
            'injection_sim_time': self.get_clock().now().nanoseconds / 1e9,
            'injection_monotonic_ns': time.monotonic_ns(),
        }
        self.control_truth.publish(self.parent)
        self.control_truth.publish(self.child)
        if self.mode == 'recovered':
            self.peer_insert.publish(self.parent)
        self.receiver_blocks.publish(self.child)
        self.injected_wall_time = time.monotonic()

    def report(self):
        return {**(self.target or {}), 'observed_trace': self.observed}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('recovered', 'withheld'), required=True)
    parser.add_argument('--run-id', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--target-wait-s', type=float, default=150.0)
    parser.add_argument('--observation-s', type=float, default=35.0)
    args = parser.parse_args()
    rclpy.init()
    node = ControlInjector(args.mode, args.run_id)
    start = time.monotonic()
    try:
        while time.monotonic() - start < args.target_wait_s:
            rclpy.spin_once(node, timeout_sec=0.1)
            target = node.ready_target()
            if target and node.peer_insert.get_subscription_count() > 0 \
                    and node.receiver_blocks.get_subscription_count() > 0 \
                    and node.control_truth.get_subscription_count() > 0 \
                    and node.get_clock().now().nanoseconds > 0:
                node.inject(*target)
                break
        if node.target is None:
            raise RuntimeError('No active accepted tb2 goal and frontier before timeout')
        while time.monotonic() - node.injected_wall_time < args.observation_s:
            rclpy.spin_once(node, timeout_sec=0.1)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(node.report(), indent=2) + '\n', encoding='utf-8')
        print(json.dumps({
            'injected': node.target,
            'observed_stages': [item['stage'] for item in node.observed],
        }), flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
