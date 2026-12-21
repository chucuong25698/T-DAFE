from fl_dag_msgs.msg import DAGBlock, FrontierEvent, NetworkDecision
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import robot_list, run_directory, stamp_to_float
from .csv_writer import CsvWriter


class GroundTruthRegistryNode(Node):
    def __init__(self) -> None:
        super().__init__('ground_truth_registry')
        self.declare_parameter('run_id', 'debug_run')
        self.declare_parameter('output_dir', 'results')
        self.declare_parameter('robots', 'tb1,tb2,tb3')
        self._run_id = str(self.get_parameter('run_id').value)
        directory = run_directory(self.get_parameter('output_dir').value, self._run_id)
        self._events = CsvWriter(directory / 'frontier_events.csv', [
            'run_id', 'sim_time', 'origin_robot_id', 'event_id', 'event_type',
            'frontier_id', 'state_after_event', 'source_block_id', 'pose_x',
            'pose_y', 'pose_frame_id', 'local_sequence',
        ])
        self._blocks = CsvWriter(directory / 'ground_truth_blocks.csv', [
            'run_id', 'sim_time', 'origin_robot_id', 'block_id', 'round_id',
            'parent_count', 'parent_ids', 'event_count', 'payload_bytes',
        ])
        self._transmitted_blocks = CsvWriter(directory / 'transmitted_blocks.csv', [
            'run_id', 'sim_time', 'origin_robot_id', 'block_id', 'round_id',
            'parent_count', 'parent_ids', 'event_count', 'payload_bytes',
        ])
        self._block_events = CsvWriter(directory / 'block_events.csv', [
            'run_id', 'sim_time', 'origin_robot_id', 'block_id', 'event_id',
            'frontier_id', 'event_type', 'state_after_event', 'local_sequence',
        ])
        self._control_blocks = CsvWriter(directory / 'control_blocks.csv', [
            'run_id', 'sim_time', 'origin_robot_id', 'block_id', 'round_id',
            'parent_count', 'parent_ids', 'event_count', 'payload_bytes',
        ])
        self._network = CsvWriter(directory / 'network_ground_truth.csv', [
            'run_id', 'sim_time', 'sender', 'receiver', 'channel', 'message_id',
            'payload_bytes', 'decision', 'configured_delay_ms',
            'actual_delay_ms', 'seed',
        ])
        self._input_subscriptions = []
        for robot in robot_list(self.get_parameter('robots').value):
            self._input_subscriptions.append(self.create_subscription(
                FrontierEvent, f'/{robot}/fl_dag/events/raw', self._on_event, 1000
            ))
            self._input_subscriptions.append(self.create_subscription(
                DAGBlock, f'/{robot}/fl_dag/blocks/local', self._on_block, 1000
            ))
            self._input_subscriptions.append(self.create_subscription(
                DAGBlock, f'/{robot}/fl_dag/tx/blocks',
                self._on_transmitted_block, 1000,
            ))
        self._input_subscriptions.append(self.create_subscription(
            NetworkDecision, '/evaluation/network_decisions', self._on_network, 5000
        ))
        self._input_subscriptions.append(self.create_subscription(
            DAGBlock, '/evaluation/control_blocks', self._on_control_block, 1000
        ))

    def _on_event(self, msg: FrontierEvent) -> None:
        self._events.write({
            'run_id': self._run_id,
            'sim_time': stamp_to_float(msg.timestamp),
            'origin_robot_id': msg.robot_id,
            'event_id': msg.event_id,
            'event_type': msg.event_type,
            'frontier_id': msg.frontier_id,
            'state_after_event': msg.state_after_event,
            'source_block_id': msg.source_block_id,
            'pose_x': msg.pose_x,
            'pose_y': msg.pose_y,
            'pose_frame_id': msg.pose_frame_id,
            'local_sequence': msg.local_sequence,
        })

    def _on_block(self, msg: DAGBlock) -> None:
        self._blocks.write({
            'run_id': self._run_id,
            'sim_time': stamp_to_float(msg.timestamp),
            'origin_robot_id': msg.robot_id,
            'block_id': msg.block_id,
            'round_id': msg.round_id,
            'parent_count': len(msg.parent_hashes),
            'parent_ids': '|'.join(msg.parent_hashes),
            'event_count': len(msg.events),
            'payload_bytes': msg.payload_bytes,
        })

    def _on_transmitted_block(self, msg: DAGBlock) -> None:
        timestamp = stamp_to_float(msg.timestamp)
        self._transmitted_blocks.write({
            'run_id': self._run_id,
            'sim_time': timestamp,
            'origin_robot_id': msg.robot_id,
            'block_id': msg.block_id,
            'round_id': msg.round_id,
            'parent_count': len(msg.parent_hashes),
            'parent_ids': '|'.join(msg.parent_hashes),
            'event_count': len(msg.events),
            'payload_bytes': msg.payload_bytes,
        })
        self._write_block_events(msg, timestamp)

    def _write_block_events(self, msg: DAGBlock, timestamp: float) -> None:
        for event in msg.events:
            self._block_events.write({
                'run_id': self._run_id,
                'sim_time': timestamp,
                'origin_robot_id': msg.robot_id,
                'block_id': msg.block_id,
                'event_id': event.event_id,
                'frontier_id': event.frontier_id,
                'event_type': event.event_type,
                'state_after_event': event.state_after_event,
                'local_sequence': event.local_sequence,
            })

    def _on_control_block(self, msg: DAGBlock) -> None:
        """Record synthetic ground truth without claiming network transmission."""
        timestamp = stamp_to_float(msg.timestamp)
        self._control_blocks.write({
            'run_id': self._run_id,
            'sim_time': timestamp,
            'origin_robot_id': msg.robot_id,
            'block_id': msg.block_id,
            'round_id': msg.round_id,
            'parent_count': len(msg.parent_hashes),
            'parent_ids': '|'.join(msg.parent_hashes),
            'event_count': len(msg.events),
            'payload_bytes': msg.payload_bytes,
        })
        self._write_block_events(msg, timestamp)

    def _on_network(self, msg: NetworkDecision) -> None:
        self._network.write({
            'run_id': self._run_id,
            'sim_time': stamp_to_float(msg.timestamp),
            'sender': msg.sender,
            'receiver': msg.receiver,
            'channel': msg.channel,
            'message_id': msg.message_id,
            'payload_bytes': msg.payload_bytes,
            'decision': msg.decision,
            'configured_delay_ms': msg.configured_delay_ms,
            'actual_delay_ms': msg.actual_delay_ms,
            'seed': msg.seed,
        })

    def destroy_node(self):
        self._events.close()
        self._blocks.close()
        self._transmitted_blocks.close()
        self._block_events.close()
        self._control_blocks.close()
        self._network.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GroundTruthRegistryNode()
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
