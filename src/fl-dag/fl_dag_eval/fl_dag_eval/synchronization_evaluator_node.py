import itertools

from fl_dag_msgs.msg import (
    FrontierStateSnapshot, GraphSummary, NetworkDecision, SyncTrace,
)
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import robot_list, run_directory, stamp_to_float
from .csv_writer import CsvWriter
from .metric_formulas import (
    divergence_rate, missing_parent_detection_rate, recovered_block_ratio,
)


def _requested_recovery_count(recovered, requested) -> int:
    """Count recovered robot/block pairs that were actually requested."""
    return len(set(recovered) & set(requested))


def _bounded_detection_count(detected, dropped) -> int:
    """Keep the online diagnostic ratio bounded until GT post-processing.

    Network drops alone are not the complete set of actual missing-parent
    opportunities: delayed/reordered child blocks can also expose an absent
    parent.  The publication metric is recomputed from the block parent graph
    and SyncTrace timeline by benchmark_analysis.  This online value remains a
    conservative diagnostic and must never exceed its provisional denominator.
    """
    return min(len(detected), len(dropped))


class SynchronizationEvaluatorNode(Node):
    def __init__(self) -> None:
        super().__init__('synchronization_evaluator')
        self.declare_parameter('run_id', 'debug_run')
        self.declare_parameter('output_dir', 'results')
        self.declare_parameter('robots', 'tb1,tb2,tb3')
        self._run_id = str(self.get_parameter('run_id').value)
        self._robots = robot_list(self.get_parameter('robots').value)
        directory = run_directory(self.get_parameter('output_dir').value, self._run_id)
        self._sync_writer = CsvWriter(directory / 'sync_metrics.csv', [
            'run_id', 'robot_id', 'block_id', 'child_block_id', 'rx_time',
            'missing_detected_time', 'missing_parent_detection_latency',
            'request_time', 'recovered_time', 'detection_to_recovery_latency',
        ])
        self._state_writer = CsvWriter(directory / 'frontier_states.csv', [
            'run_id', 'sim_time', 'robot_id', 'frontier_id', 'pose_x', 'pose_y',
            'pose_frame_id', 'current_state', 'created_by', 'selected_by',
            'released_by', 'completed_by', 'confidence', 'is_stale',
            'is_terminal', 'last_event_id', 'last_block_id', 'history_event_count',
            'applied_event_count', 'applied_block_count',
        ])
        self._graph_writer = CsvWriter(directory / 'graph_summary.csv', [
            'run_id', 'sim_time', 'robot_id', 'frontier_entity_count',
            'active_frontier_count', 'event_count', 'block_count',
            'pending_block_count', 'missing_parent_count', 'stale_event_count',
        ])
        self._div_writer = CsvWriter(directory / 'frontier_divergence.csv', [
            'run_id', 'sim_time', 'frontier_id', 'robot_a', 'state_a',
            'robot_b', 'state_b', 'disagree',
        ])
        self._summary_writer = CsvWriter(directory / 'sync_summary.csv', [
            'run_id', 'sim_time', 'true_dropped_blocks', 'detected_missing',
            'requested_missing', 'recovered_blocks', 'mpdr', 'rbr',
            'comparable_states', 'disagree_states', 'fsdr',
        ])
        self._dropped = set()
        self._detected = {}
        self._requested = {}
        self._recovered = set()
        self._latest_states = {}
        self._last_state_signatures = {}
        self._rx_times = {}
        self._comparable = 0
        self._disagree = 0
        self._input_subscriptions = []
        for robot in self._robots:
            self._input_subscriptions.append(self.create_subscription(
                SyncTrace, f'/{robot}/fl_dag/sync_trace', self._on_trace, 2000
            ))
            self._input_subscriptions.append(self.create_subscription(
                FrontierStateSnapshot, f'/{robot}/fl_dag/frontier_states',
                self._on_state, 100,
            ))
            self._input_subscriptions.append(self.create_subscription(
                GraphSummary, f'/{robot}/fl_dag/graph_summary',
                self._on_graph, 100,
            ))
        self._input_subscriptions.append(self.create_subscription(
            NetworkDecision, '/evaluation/network_decisions', self._on_network, 5000
        ))
        self.create_timer(1.0, self._evaluate_states)

    def _on_network(self, msg: NetworkDecision) -> None:
        if msg.channel == 'blocks' and msg.decision in {
            NetworkDecision.DROP, NetworkDecision.BLACKOUT,
        }:
            self._dropped.add((msg.receiver, msg.message_id))

    def _on_trace(self, msg: SyncTrace) -> None:
        timestamp = stamp_to_float(msg.timestamp)
        if msg.action == SyncTrace.RX:
            self._rx_times[(msg.robot_id, msg.block_id)] = timestamp
        elif msg.action == SyncTrace.MISSING_DETECTED:
            self._detected[(msg.robot_id, msg.related_block_id)] = {
                'time': timestamp,
                'child_block_id': msg.block_id,
                'rx_time': self._rx_times.get((msg.robot_id, msg.block_id), 0.0),
            }
        elif msg.action == SyncTrace.REQUESTED:
            self._requested.setdefault((msg.robot_id, msg.related_block_id), timestamp)
        elif msg.action == SyncTrace.RECOVERED:
            key = (msg.robot_id, msg.block_id)
            self._recovered.add(key)
            detection = self._detected.get(key, {})
            detected = float(detection.get('time', 0.0))
            rx_time = float(detection.get('rx_time', 0.0))
            requested = self._requested.get(key, 0.0)
            self._sync_writer.write({
                'run_id': self._run_id,
                'robot_id': msg.robot_id,
                'block_id': msg.block_id,
                'child_block_id': detection.get('child_block_id', ''),
                'rx_time': rx_time,
                'missing_detected_time': detected,
                'missing_parent_detection_latency': (
                    detected - rx_time if detected and rx_time else 0.0
                ),
                'request_time': requested,
                'recovered_time': timestamp,
                'detection_to_recovery_latency': timestamp - detected if detected else 0.0,
            })

    def _on_state(self, msg: FrontierStateSnapshot) -> None:
        self._latest_states[msg.robot_id] = {
            frontier.frontier_id: frontier.current_state for frontier in msg.frontiers
        }
        sim_time = stamp_to_float(msg.timestamp)
        for frontier in msg.frontiers:
            signature = (
                int(frontier.current_state), frontier.last_event_id,
                frontier.last_block_id, bool(frontier.is_stale),
                bool(frontier.is_terminal), frontier.selected_by,
                frontier.released_by, frontier.completed_by,
            )
            key = (msg.robot_id, frontier.frontier_id)
            if self._last_state_signatures.get(key) == signature:
                continue
            self._last_state_signatures[key] = signature
            self._state_writer.write({
                'run_id': self._run_id,
                'sim_time': sim_time,
                'robot_id': msg.robot_id,
                'frontier_id': frontier.frontier_id,
                'pose_x': frontier.pose.pose.position.x,
                'pose_y': frontier.pose.pose.position.y,
                'pose_frame_id': frontier.pose.header.frame_id,
                'current_state': frontier.current_state,
                'created_by': frontier.created_by,
                'selected_by': frontier.selected_by,
                'released_by': frontier.released_by,
                'completed_by': frontier.completed_by,
                'confidence': frontier.confidence,
                'is_stale': int(frontier.is_stale),
                'is_terminal': int(frontier.is_terminal),
                'last_event_id': frontier.last_event_id,
                'last_block_id': frontier.last_block_id,
                'history_event_count': len(frontier.history_event_ids),
                'applied_event_count': msg.applied_event_count,
                'applied_block_count': msg.applied_block_count,
            })

    def _on_graph(self, msg: GraphSummary) -> None:
        self._graph_writer.write({
            'run_id': self._run_id,
            'sim_time': stamp_to_float(msg.timestamp),
            'robot_id': msg.robot_id,
            'frontier_entity_count': msg.frontier_entity_count,
            'active_frontier_count': msg.active_frontier_count,
            'event_count': msg.event_count,
            'block_count': msg.block_count,
            'pending_block_count': msg.pending_block_count,
            'missing_parent_count': msg.missing_parent_count,
            'stale_event_count': msg.stale_event_count,
        })

    def _evaluate_states(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        comparable = 0
        disagree = 0
        for robot_a, robot_b in itertools.combinations(sorted(self._latest_states), 2):
            states_a = self._latest_states[robot_a]
            states_b = self._latest_states[robot_b]
            for frontier_id in sorted(set(states_a) & set(states_b)):
                different = int(states_a[frontier_id] != states_b[frontier_id])
                comparable += 1
                disagree += different
                self._div_writer.write({
                    'run_id': self._run_id,
                    'sim_time': now,
                    'frontier_id': frontier_id,
                    'robot_a': robot_a,
                    'state_a': states_a[frontier_id],
                    'robot_b': robot_b,
                    'state_b': states_b[frontier_id],
                    'disagree': different,
                })
        self._comparable += comparable
        self._disagree += disagree
        self._summary_writer.write({
            'run_id': self._run_id,
            'sim_time': now,
            'true_dropped_blocks': len(self._dropped),
            'detected_missing': len(self._detected),
            'requested_missing': len(self._requested),
            'recovered_blocks': len(self._recovered),
            'mpdr': missing_parent_detection_rate(
                _bounded_detection_count(self._detected, self._dropped),
                len(self._dropped),
            ),
            'rbr': recovered_block_ratio(
                _requested_recovery_count(self._recovered, self._requested),
                len(self._requested),
            ),
            'comparable_states': self._comparable,
            'disagree_states': self._disagree,
            'fsdr': divergence_rate(self._disagree, self._comparable),
        })

    def destroy_node(self):
        self._sync_writer.close()
        self._state_writer.close()
        self._graph_writer.close()
        self._div_writer.close()
        self._summary_writer.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SynchronizationEvaluatorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as exc:
        if rclpy.ok() or 'Unable to convert call argument' not in str(exc):
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
