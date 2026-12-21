from fl_dag.core import BlockStore
from fl_dag_msgs.msg import (
    BlockStatus, CausalTrace, DAGBlock, DAGHeads, GraphSummary, MissingBlock, SyncTrace,
)
from fl_dag_msgs.srv import GetBlock
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import RELIABLE_QOS, STATE_QOS, publish_causal, publish_trace


class DAGStoreNode(Node):
    def __init__(self) -> None:
        super().__init__('dag_store')
        self.declare_parameter('robot_id', 'tb1')
        self.declare_parameter('run_id', '')
        self.declare_parameter('attempt_id', 'attempt_001')
        self.declare_parameter('insert_topic', 'fl_dag/store/insert')
        self.declare_parameter('ready_topic', 'fl_dag/blocks/ready')
        self.declare_parameter('missing_topic', 'fl_dag/store/missing')
        self.declare_parameter('status_topic', 'fl_dag/block_status')
        self.declare_parameter('heads_topic', 'fl_dag/store/heads')
        self.declare_parameter('summary_topic', 'fl_dag/graph_summary')
        self.declare_parameter('trace_topic', 'fl_dag/sync_trace')
        self.declare_parameter('cache_ttl', 0.0)

        self._robot_id = str(self.get_parameter('robot_id').value)
        self._store = BlockStore()
        self._ready_pub = self.create_publisher(
            DAGBlock, str(self.get_parameter('ready_topic').value), RELIABLE_QOS
        )
        self._missing_pub = self.create_publisher(
            MissingBlock, str(self.get_parameter('missing_topic').value), RELIABLE_QOS
        )
        self._status_pub = self.create_publisher(
            BlockStatus, str(self.get_parameter('status_topic').value), RELIABLE_QOS
        )
        self._heads_pub = self.create_publisher(
            DAGHeads, str(self.get_parameter('heads_topic').value), STATE_QOS
        )
        self._summary_pub = self.create_publisher(
            GraphSummary, str(self.get_parameter('summary_topic').value), STATE_QOS
        )
        self._trace_pub = self.create_publisher(
            SyncTrace, str(self.get_parameter('trace_topic').value), RELIABLE_QOS
        )
        self._causal_pub = self.create_publisher(
            CausalTrace, 'fl_dag/causal_trace', RELIABLE_QOS
        )
        self.create_subscription(
            DAGBlock, str(self.get_parameter('insert_topic').value),
            self._on_insert, RELIABLE_QOS,
        )
        self.create_service(GetBlock, 'fl_dag/store/get_block', self._get_block)
        self.create_timer(1.0, self._publish_summary)
        self.create_timer(5.0, self._prune)
        self._publish_heads()

    def _on_insert(self, block: DAGBlock) -> None:
        result = self._store.insert(block)
        status = BlockStatus()
        status.robot_id = self._robot_id
        status.block_id = block.block_id
        status.timestamp = self.get_clock().now().to_msg()
        status.accepted = result.accepted
        status.duplicate = result.duplicate
        status.recovered = result.recovered
        status.missing_parent_hashes = result.missing_parents
        status.causal_ready = any(item.block_id == block.block_id for item in result.ready_blocks)
        status.reject_reason = result.reject_reason
        self._status_pub.publish(status)

        if not result.accepted:
            publish_trace(
                self, self._trace_pub, SyncTrace.REJECTED,
                block_id=block.block_id, detail=result.reject_reason,
            )
            return
        publish_trace(
            self, self._trace_pub,
            SyncTrace.DUPLICATE if result.duplicate else SyncTrace.ACCEPTED,
            block_id=block.block_id,
            payload_bytes=block.payload_bytes,
            detail='recovered' if result.recovered else '',
        )
        if result.recovered:
            publish_trace(
                self, self._trace_pub, SyncTrace.RECOVERED,
                block_id=block.block_id, payload_bytes=block.payload_bytes,
            )
            publish_causal(
                self, self._causal_pub, 'RECOVERED', block_id=block.block_id,
                parent_block_id=','.join(block.parent_hashes),
            )
        for missing_hash in result.missing_parents:
            request = MissingBlock()
            request.requester_robot_id = self._robot_id
            request.missing_block_hash = missing_hash
            request.request_time = self.get_clock().now().to_msg()
            request.retry_count = 0
            publish_trace(
                self, self._trace_pub, SyncTrace.MISSING_DETECTED,
                block_id=block.block_id, related_block_id=missing_hash,
            )
            publish_causal(
                self, self._causal_pub, 'MISSING_DETECTED',
                block_id=block.block_id, parent_block_id=missing_hash,
            )
            self._missing_pub.publish(request)
        for ready in result.ready_blocks:
            self._ready_pub.publish(ready)
            publish_trace(
                self, self._trace_pub, SyncTrace.CAUSAL_READY,
                block_id=ready.block_id, payload_bytes=ready.payload_bytes,
            )
            publish_causal(
                self, self._causal_pub, 'CAUSAL_READY', block_id=ready.block_id,
                parent_block_id=','.join(ready.parent_hashes),
            )
        self._publish_heads()

    def _get_block(self, request: GetBlock.Request, response: GetBlock.Response):
        block = self._store.get_block(request.block_id)
        response.found = block is not None
        if block is not None:
            response.block = block
        else:
            response.reason = 'not_found_or_expired'
        return response

    def _publish_heads(self) -> None:
        msg = DAGHeads()
        msg.robot_id = self._robot_id
        msg.timestamp = self.get_clock().now().to_msg()
        msg.block_ids = self._store.heads()
        self._heads_pub.publish(msg)

    def _publish_summary(self) -> None:
        msg = GraphSummary()
        msg.robot_id = self._robot_id
        msg.block_count = self._store.block_count()
        msg.event_count = self._store.event_count()
        msg.pending_block_count = self._store.pending_block_count()
        msg.missing_parent_count = len(self._store.missing_parent_hashes())
        msg.timestamp = self.get_clock().now().to_msg()
        self._summary_pub.publish(msg)

    def _prune(self) -> None:
        ttl = float(self.get_parameter('cache_ttl').value)
        if self._store.prune_older_than(ttl):
            self._publish_heads()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DAGStoreNode()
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
