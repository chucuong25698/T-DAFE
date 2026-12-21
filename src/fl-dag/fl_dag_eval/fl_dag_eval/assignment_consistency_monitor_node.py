from collections import defaultdict

from fl_dag_msgs.msg import DecisionTrace, FrontierStateSnapshot, GraphSummary
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import robot_list, run_directory, stamp_to_float
from .csv_writer import CsvWriter


class AssignmentConsistencyMonitorNode(Node):
    def __init__(self) -> None:
        super().__init__('assignment_consistency_monitor')
        self.declare_parameter('run_id', 'debug_run')
        self.declare_parameter('output_dir', 'results')
        self.declare_parameter('robots', 'tb1,tb2,tb3')
        self.declare_parameter('decision_window_s', 2.0)
        self._run_id = str(self.get_parameter('run_id').value)
        self._robots = robot_list(self.get_parameter('robots').value)
        directory = run_directory(self.get_parameter('output_dir').value, self._run_id)
        self._writer = CsvWriter(directory / 'assignment_consistency.csv', [
            'run_id', 'sim_time', 'decision_window_id', 'robots',
            'comparable_snapshot', 'consistent', 'conflict_detected',
            'conflict_duration_s', 'tie_break_reason', 'graph_head_set',
            'assignment_solver', 'candidate_count', 'robot_count',
        ])
        self._latest_state_counts = {}
        self._graph_heads = {}
        self._selected = {}
        self._input_subscriptions = []
        for robot in self._robots:
            self._input_subscriptions.append(self.create_subscription(
                DecisionTrace, f'/{robot}/t_dafe/decision_trace',
                self._on_trace, 200,
            ))
            self._input_subscriptions.append(self.create_subscription(
                FrontierStateSnapshot, f'/{robot}/fl_dag/frontier_states',
                lambda msg, r=robot: self._on_state(r, msg), 20,
            ))
            self._input_subscriptions.append(self.create_subscription(
                GraphSummary, f'/{robot}/fl_dag/graph_summary',
                lambda msg, r=robot: self._on_graph(r, msg), 20,
            ))

    def _on_state(self, robot: str, msg: FrontierStateSnapshot) -> None:
        self._latest_state_counts[robot] = len(msg.frontiers)

    def _on_graph(self, robot: str, msg: GraphSummary) -> None:
        self._graph_heads[robot] = (
            f'blocks={msg.block_count},pending={msg.pending_block_count},'
            f'missing={msg.missing_parent_count}'
        )

    def _window_id(self, stamp: float) -> int:
        window = max(float(self.get_parameter('decision_window_s').value), 1e-6)
        return int(stamp // window)

    def _on_trace(self, msg: DecisionTrace) -> None:
        if not msg.selected:
            return
        stamp = stamp_to_float(msg.timestamp)
        window_id = self._window_id(stamp)
        self._selected[msg.robot_id] = (stamp, window_id, msg)
        by_frontier = defaultdict(list)
        for robot, (_, robot_window, trace) in self._selected.items():
            if robot_window == window_id:
                by_frontier[trace.frontier_id].append(robot)
        conflicts = {
            frontier: robots for frontier, robots in by_frontier.items()
            if len(robots) > 1
        }
        comparable = len(set(self._latest_state_counts.values())) <= 1
        heads = '|'.join(
            f'{robot}:{self._graph_heads.get(robot, "")}' for robot in self._robots
        )
        self._writer.write({
            'run_id': self._run_id,
            'sim_time': stamp,
            'decision_window_id': window_id,
            'robots': ','.join(self._robots),
            'comparable_snapshot': int(comparable),
            'consistent': int(comparable and not conflicts),
            'conflict_detected': int(bool(conflicts)),
            'conflict_duration_s': 0.0,
            'tie_break_reason': 'deterministic_frontier_id',
            'graph_head_set': heads,
            'assignment_solver': msg.assignment_solver,
            'candidate_count': msg.candidate_count,
            'robot_count': msg.robot_count,
        })

    def destroy_node(self):
        self._writer.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AssignmentConsistencyMonitorNode()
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
