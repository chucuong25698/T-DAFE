from fl_dag_msgs.msg import SyncTrace
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import robot_list, run_directory, stamp_to_float
from .csv_writer import CsvWriter


class BlockMetricsNode(Node):
    def __init__(self) -> None:
        super().__init__('block_metrics')
        self.declare_parameter('run_id', 'debug_run')
        self.declare_parameter('output_dir', 'results')
        self.declare_parameter('robots', 'tb1,tb2,tb3')
        self._run_id = str(self.get_parameter('run_id').value)
        directory = run_directory(self.get_parameter('output_dir').value, self._run_id)
        self._writer = CsvWriter(directory / 'block_metrics.csv', [
            'run_id', 'robot_id', 'sim_time', 'action', 'block_id',
            'related_block_id', 'event_id', 'payload_bytes', 'retry_count', 'detail',
        ])
        self._input_subscriptions = [
            self.create_subscription(
                SyncTrace, f'/{robot}/fl_dag/sync_trace', self._on_trace, 2000
            )
            for robot in robot_list(self.get_parameter('robots').value)
        ]

    def _on_trace(self, msg: SyncTrace) -> None:
        self._writer.write({
            'run_id': self._run_id,
            'robot_id': msg.robot_id,
            'sim_time': stamp_to_float(msg.timestamp),
            'action': msg.action,
            'block_id': msg.block_id,
            'related_block_id': msg.related_block_id,
            'event_id': msg.event_id,
            'payload_bytes': msg.payload_bytes,
            'retry_count': msg.retry_count,
            'detail': msg.detail,
        })

    def destroy_node(self):
        self._writer.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BlockMetricsNode()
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
