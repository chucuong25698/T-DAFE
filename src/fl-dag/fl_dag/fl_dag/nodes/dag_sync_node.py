from fl_dag.core import make_block, validate_block
from fl_dag_msgs.msg import CausalTrace, DAGAck, DAGBlock, FrontierEvent, SyncTrace
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import RELIABLE_QOS, publish_causal, publish_trace


class DAGSyncNode(Node):
    def __init__(self) -> None:
        super().__init__('dag_sync')
        self.declare_parameter('robot_id', 'tb1')
        self.declare_parameter('run_id', '')
        self.declare_parameter('attempt_id', 'attempt_001')
        self.declare_parameter('blocks_local_topic', 'fl_dag/blocks/local')
        self.declare_parameter('store_insert_topic', 'fl_dag/store/insert')
        self.declare_parameter('tx_blocks_topic', 'fl_dag/tx/blocks')
        self.declare_parameter('rx_blocks_topic', 'fl_dag/rx/blocks')
        self.declare_parameter('rx_retransmit_topic', 'fl_dag/rx/retransmits')
        self.declare_parameter('tx_ack_topic', 'fl_dag/tx/acks')
        self.declare_parameter('rx_ack_topic', 'fl_dag/rx/acks')
        self.declare_parameter('trace_topic', 'fl_dag/sync_trace')
        self.declare_parameter('transport_mode', 'dag')
        self.declare_parameter('robots', 'tb1,tb2,tb3')
        self.declare_parameter('ack_retry_period_s', 2.0)

        self._robot_id = str(self.get_parameter('robot_id').value)
        self._transport_mode = str(self.get_parameter('transport_mode').value)
        self._expected_peers = {
            item.strip()
            for item in str(self.get_parameter('robots').value).split(',')
            if item.strip() and item.strip() != self._robot_id
        }
        self._pending_acks = {}
        self._shared_round_id = 0
        self._last_shared_head = ''
        self._timestamp_table = {}
        self._tx_blocks = self.create_publisher(
            DAGBlock, str(self.get_parameter('tx_blocks_topic').value), RELIABLE_QOS
        )
        self._tx_ack = self.create_publisher(
            DAGAck, str(self.get_parameter('tx_ack_topic').value), RELIABLE_QOS
        )
        self._insert = self.create_publisher(
            DAGBlock, str(self.get_parameter('store_insert_topic').value), RELIABLE_QOS
        )
        self._trace = self.create_publisher(
            SyncTrace, str(self.get_parameter('trace_topic').value), RELIABLE_QOS
        )
        self._causal = self.create_publisher(CausalTrace, 'fl_dag/causal_trace', RELIABLE_QOS)
        self.create_subscription(
            DAGBlock, str(self.get_parameter('blocks_local_topic').value),
            self._on_local, RELIABLE_QOS,
        )
        self.create_subscription(
            DAGBlock, str(self.get_parameter('rx_blocks_topic').value),
            lambda msg: self._on_remote(msg, False), RELIABLE_QOS,
        )
        self.create_subscription(
            DAGBlock, str(self.get_parameter('rx_retransmit_topic').value),
            lambda msg: self._on_remote(msg, True), RELIABLE_QOS,
        )
        self.create_subscription(
            DAGAck, str(self.get_parameter('rx_ack_topic').value),
            self._on_ack, RELIABLE_QOS,
        )
        self.create_timer(
            max(
                0.25,
                float(self.get_parameter('ack_retry_period_s').value),
            ),
            self._retry_unacked,
        )

    def _on_local(self, block: DAGBlock) -> None:
        outgoing = self._outgoing_block(block)
        if outgoing is None:
            return
        if self._expected_peers:
            self._pending_acks[outgoing.block_id] = {
                'block': outgoing,
                'awaiting': set(self._expected_peers),
            }
        self._tx_blocks.publish(outgoing)
        publish_trace(
            self, self._trace, SyncTrace.TX,
            block_id=outgoing.block_id, payload_bytes=outgoing.payload_bytes,
            detail=self._transport_mode,
        )

    def _outgoing_block(self, block: DAGBlock):
        if self._transport_mode == 'no_sharing':
            return None
        if self._transport_mode == 'dag':
            return block

        events = list(block.events)
        if self._transport_mode == 'goal_only':
            shared_types = {
                FrontierEvent.TYPE_SELECTED,
                FrontierEvent.TYPE_STARTED,
                FrontierEvent.TYPE_COMPLETED,
                FrontierEvent.TYPE_FAILED,
                FrontierEvent.TYPE_RELEASED,
                FrontierEvent.TYPE_CANCELLED_STALE,
            }
            events = [event for event in events if int(event.event_type) in shared_types]
        elif self._transport_mode == 'timestamp_table':
            for event in events:
                current = self._timestamp_table.get(event.frontier_id)
                if current is None or self._event_order(event) >= self._event_order(current):
                    self._timestamp_table[event.frontier_id] = event
            events = [
                self._timestamp_table[key] for key in sorted(self._timestamp_table)
            ]
        else:
            self.get_logger().warning(
                f'Unknown transport_mode={self._transport_mode}; disabling sharing.'
            )
            return None

        if not events:
            return None
        self._shared_round_id += 1
        parents = []
        outgoing = make_block(
            self._robot_id,
            self._shared_round_id,
            parents,
            events,
            timestamp=block.timestamp,
        )
        self._last_shared_head = outgoing.block_id
        return outgoing

    @staticmethod
    def _event_order(event: FrontierEvent):
        return (
            int(event.timestamp.sec), int(event.timestamp.nanosec),
            event.robot_id, int(event.local_sequence), event.event_id,
        )

    def _on_remote(self, block: DAGBlock, retransmit: bool) -> None:
        if block.robot_id == self._robot_id and not retransmit:
            return
        valid, reason = validate_block(block)
        ack = DAGAck()
        ack.block_id = block.block_id
        ack.ack_robot_id = self._robot_id
        ack.ack_time = self.get_clock().now().to_msg()
        ack.accepted = valid
        ack.reject_reason = reason
        self._tx_ack.publish(ack)
        publish_trace(
            self, self._trace, SyncTrace.RX,
            block_id=block.block_id, payload_bytes=block.payload_bytes,
            detail='retransmit' if retransmit else 'blocks',
        )
        publish_causal(
            self, self._causal, 'RECEIVED', block_id=block.block_id,
            parent_block_id=','.join(block.parent_hashes),
            detail=f'retransmit={retransmit};valid={valid}',
        )
        if valid:
            self._insert.publish(block)

    def _on_ack(self, ack: DAGAck) -> None:
        publish_trace(
            self, self._trace,
            SyncTrace.ACCEPTED if ack.accepted else SyncTrace.REJECTED,
            block_id=ack.block_id, detail=f'ack:{ack.ack_robot_id}:{ack.reject_reason}',
        )
        pending = self._pending_acks.get(ack.block_id)
        if pending is None or not ack.accepted:
            return
        pending['awaiting'].discard(ack.ack_robot_id)
        if not pending['awaiting']:
            self._pending_acks.pop(ack.block_id, None)

    def _retry_unacked(self) -> None:
        for block_id, pending in list(self._pending_acks.items()):
            awaiting = sorted(pending['awaiting'])
            if not awaiting:
                self._pending_acks.pop(block_id, None)
                continue
            block = pending['block']
            self._tx_blocks.publish(block)
            publish_trace(
                self, self._trace, SyncTrace.TX,
                block_id=block.block_id,
                payload_bytes=block.payload_bytes,
                detail=f'ack_retry:awaiting={",".join(awaiting)}',
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DAGSyncNode()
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
