"""Persist source-stamped causal events for recovery-to-navigation auditing."""

from fl_dag_msgs.msg import CausalTrace
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import robot_list, run_directory, stamp_to_float
from .csv_writer import CsvWriter


FIELDS = (
    'run_id', 'attempt_id', 'robot_id', 'sim_time', 'monotonic_ns',
    'stage', 'parent_block_id', 'block_id', 'event_id', 'frontier_id',
    'goal_uuid', 'nav_status', 'detail',
)


class CausalTraceRecorderNode(Node):
    def __init__(self) -> None:
        super().__init__('causal_trace_recorder')
        self.declare_parameter('run_id', 'debug_run')
        self.declare_parameter('attempt_id', 'attempt_001')
        self.declare_parameter('output_dir', 'results')
        self.declare_parameter('robots', 'tb1,tb2,tb3')
        self._run_id = str(self.get_parameter('run_id').value)
        self._attempt_id = str(self.get_parameter('attempt_id').value)
        directory = run_directory(self.get_parameter('output_dir').value, self._run_id)
        self._writer = CsvWriter(directory / 'causal_trace.csv', FIELDS)
        self._subscriptions = [
            self.create_subscription(
                CausalTrace, f'/{robot}/fl_dag/causal_trace', self._on_trace, 2000,
            )
            for robot in robot_list(self.get_parameter('robots').value)
        ]

    def _on_trace(self, msg: CausalTrace) -> None:
        if msg.run_id != self._run_id or msg.attempt_id != self._attempt_id:
            self.get_logger().warning(
                f'Ignoring trace from {msg.run_id}/{msg.attempt_id}'
            )
            return
        self._writer.write({
            'run_id': msg.run_id,
            'attempt_id': self._attempt_id,
            'robot_id': msg.robot_id,
            'sim_time': stamp_to_float(msg.sim_time),
            'monotonic_ns': int(msg.monotonic_ns),
            'stage': msg.stage,
            'parent_block_id': msg.parent_block_id,
            'block_id': msg.block_id,
            'event_id': msg.event_id,
            'frontier_id': msg.frontier_id,
            'goal_uuid': msg.goal_uuid,
            'nav_status': msg.nav_status,
            'detail': msg.detail,
        })

    def destroy_node(self):
        self._writer.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CausalTraceRecorderNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
