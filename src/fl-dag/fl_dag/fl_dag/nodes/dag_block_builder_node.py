import threading
from typing import List

from fl_dag.core import make_block
from fl_dag_msgs.msg import DAGBlock, DAGHeads, FrontierEvent, SyncTrace
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import EVENT_QOS, RELIABLE_QOS, STATE_QOS, publish_trace


class DAGBlockBuilderNode(Node):
    def __init__(self) -> None:
        super().__init__('dag_block_builder')
        self.declare_parameter('robot_id', 'tb1')
        self.declare_parameter('run_id', '')
        self.declare_parameter('event_topic', 'fl_dag/events/raw')
        self.declare_parameter('heads_topic', 'fl_dag/store/heads')
        self.declare_parameter('blocks_local_topic', 'fl_dag/blocks/local')
        self.declare_parameter('store_insert_topic', 'fl_dag/store/insert')
        self.declare_parameter('trace_topic', 'fl_dag/sync_trace')
        self.declare_parameter('block_period', 1.0)
        self.declare_parameter('max_events_per_block', 10)
        self.declare_parameter('parent_head_limit', 8)

        self._robot_id = str(self.get_parameter('robot_id').value)
        self._max_events = int(self.get_parameter('max_events_per_block').value)
        self._parent_limit = int(self.get_parameter('parent_head_limit').value)
        self._pending: List[FrontierEvent] = []
        self._heads = []
        self._last_local_head = ''
        self._round_id = 0
        self._lock = threading.Lock()
        self._local_pub = self.create_publisher(
            DAGBlock, str(self.get_parameter('blocks_local_topic').value), RELIABLE_QOS
        )
        self._insert_pub = self.create_publisher(
            DAGBlock, str(self.get_parameter('store_insert_topic').value), RELIABLE_QOS
        )
        self._trace_pub = self.create_publisher(
            SyncTrace, str(self.get_parameter('trace_topic').value), RELIABLE_QOS
        )
        self.create_subscription(
            FrontierEvent, str(self.get_parameter('event_topic').value),
            self._on_event, EVENT_QOS,
        )
        self.create_subscription(
            DAGHeads, str(self.get_parameter('heads_topic').value),
            self._on_heads, STATE_QOS,
        )
        self.create_timer(float(self.get_parameter('block_period').value), self._flush)

    def _on_heads(self, msg: DAGHeads) -> None:
        self._heads = list(msg.block_ids)

    def _on_event(self, msg: FrontierEvent) -> None:
        if msg.robot_id != self._robot_id:
            return
        with self._lock:
            self._pending.append(msg)
            flush = len(self._pending) >= self._max_events
        if flush:
            self._flush()

    def _flush(self) -> None:
        with self._lock:
            if not self._pending:
                return
            events = self._pending[:self._max_events]
            del self._pending[:self._max_events]
            parents = []
            if self._last_local_head:
                parents.append(self._last_local_head)
            for head in self._heads:
                if head not in parents:
                    parents.append(head)
                if len(parents) >= self._parent_limit:
                    break
            self._round_id += 1

        block = make_block(
            self._robot_id, self._round_id, parents, events,
            timestamp=self.get_clock().now().to_msg(),
        )
        self._last_local_head = block.block_id
        self._insert_pub.publish(block)
        self._local_pub.publish(block)
        publish_trace(
            self, self._trace_pub, SyncTrace.CREATED,
            block_id=block.block_id, payload_bytes=block.payload_bytes,
            detail=f'events={len(block.events)} parents={len(block.parent_hashes)}',
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DAGBlockBuilderNode()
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
