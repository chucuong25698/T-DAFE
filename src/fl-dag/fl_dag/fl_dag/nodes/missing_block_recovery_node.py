import time

from fl_dag.core import RetryPolicy
from fl_dag_msgs.msg import BlockStatus, CausalTrace, DAGBlock, MissingBlock, SyncTrace
from fl_dag_msgs.srv import GetBlock
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import RELIABLE_QOS, publish_causal, publish_trace


class MissingBlockRecoveryNode(Node):
    def __init__(self) -> None:
        super().__init__('missing_block_recovery')
        self.declare_parameter('robot_id', 'tb1')
        self.declare_parameter('run_id', '')
        self.declare_parameter('attempt_id', 'attempt_001')
        self.declare_parameter('store_missing_topic', 'fl_dag/store/missing')
        self.declare_parameter('status_topic', 'fl_dag/block_status')
        self.declare_parameter('tx_request_topic', 'fl_dag/tx/missing_requests')
        self.declare_parameter('rx_request_topic', 'fl_dag/rx/missing_requests')
        self.declare_parameter('tx_retransmit_topic', 'fl_dag/tx/retransmits')
        self.declare_parameter('trace_topic', 'fl_dag/sync_trace')
        self.declare_parameter('max_retries', 3)
        self.declare_parameter('retry_backoff', 0.5)
        self.declare_parameter('retry_multiplier', 2.0)
        self.declare_parameter('retry_jitter', 0.1)
        self.declare_parameter('seed', 0)

        self._robot_id = str(self.get_parameter('robot_id').value)
        self._policy = RetryPolicy(
            self.get_parameter('max_retries').value,
            self.get_parameter('retry_backoff').value,
            self.get_parameter('retry_multiplier').value,
            self.get_parameter('retry_jitter').value,
            self.get_parameter('seed').value,
        )
        self._pending = {}
        self._tx_request = self.create_publisher(
            MissingBlock, str(self.get_parameter('tx_request_topic').value), RELIABLE_QOS
        )
        self._tx_retransmit = self.create_publisher(
            DAGBlock, str(self.get_parameter('tx_retransmit_topic').value), RELIABLE_QOS
        )
        self._trace = self.create_publisher(
            SyncTrace, str(self.get_parameter('trace_topic').value), RELIABLE_QOS
        )
        self._causal = self.create_publisher(CausalTrace, 'fl_dag/causal_trace', RELIABLE_QOS)
        self._client = self.create_client(GetBlock, 'fl_dag/store/get_block')
        self.create_subscription(
            MissingBlock, str(self.get_parameter('store_missing_topic').value),
            self._on_local_missing, RELIABLE_QOS,
        )
        self.create_subscription(
            MissingBlock, str(self.get_parameter('rx_request_topic').value),
            self._on_remote_request, RELIABLE_QOS,
        )
        self.create_subscription(
            BlockStatus, str(self.get_parameter('status_topic').value),
            self._on_status, RELIABLE_QOS,
        )
        self.create_timer(0.1, self._retry_pending)

    def _on_local_missing(self, request: MissingBlock) -> None:
        if request.missing_block_hash in self._pending:
            return
        self._pending[request.missing_block_hash] = [0, 0.0]
        self._publish_request(request.missing_block_hash)

    def _publish_request(self, block_id: str) -> None:
        retry_count, _ = self._pending[block_id]
        request = MissingBlock()
        request.requester_robot_id = self._robot_id
        request.missing_block_hash = block_id
        request.request_time = self.get_clock().now().to_msg()
        request.retry_count = retry_count
        publish_trace(
            self, self._trace, SyncTrace.REQUESTED,
            related_block_id=block_id, retry_count=retry_count,
        )
        publish_causal(
            self, self._causal, 'REQUESTED', block_id=block_id,
            detail=f'retry_count={retry_count}',
        )
        self._tx_request.publish(request)
        self._pending[block_id][0] = retry_count + 1
        self._pending[block_id][1] = time.monotonic() + self._policy.delay(retry_count)

    def _retry_pending(self) -> None:
        now = time.monotonic()
        for block_id, (retry_count, next_time) in list(self._pending.items()):
            if now < next_time:
                continue
            if not self._policy.can_retry(retry_count):
                del self._pending[block_id]
                continue
            self._publish_request(block_id)

    def _on_status(self, status: BlockStatus) -> None:
        if status.accepted and status.block_id in self._pending:
            del self._pending[status.block_id]

    def _on_remote_request(self, request: MissingBlock) -> None:
        if request.requester_robot_id == self._robot_id or not self._client.service_is_ready():
            return
        srv_request = GetBlock.Request()
        srv_request.block_id = request.missing_block_hash
        future = self._client.call_async(srv_request)
        future.add_done_callback(
            lambda result, req=request: self._on_get_block(result, req)
        )

    def _on_get_block(self, future, request: MissingBlock) -> None:
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().warning(f'GetBlock failed: {exc}')
            return
        if not response.found:
            return
        self._tx_retransmit.publish(response.block)
        publish_trace(
            self, self._trace, SyncTrace.RETRANSMITTED,
            block_id=response.block.block_id,
            payload_bytes=response.block.payload_bytes,
            retry_count=request.retry_count,
            detail=f'to:{request.requester_robot_id}',
        )
        publish_causal(
            self, self._causal, 'RETRANSMITTED',
            block_id=response.block.block_id,
            parent_block_id=','.join(response.block.parent_hashes),
            detail=f'to={request.requester_robot_id};retry_count={request.retry_count}',
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissingBlockRecoveryNode()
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
