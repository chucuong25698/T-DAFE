import time

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from fl_dag_msgs.msg import CausalTrace, SyncTrace


RELIABLE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=500,
)

STATE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)

MAP_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

CANDIDATE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

OBSERVATION_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=500,
)

EVENT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1000,
)


def publish_trace(
    node,
    publisher,
    action: int,
    block_id: str = '',
    related_block_id: str = '',
    event_id: str = '',
    payload_bytes: int = 0,
    retry_count: int = 0,
    detail: str = '',
) -> None:
    msg = SyncTrace()
    msg.run_id = str(node.get_parameter('run_id').value)
    msg.robot_id = str(node.get_parameter('robot_id').value)
    msg.timestamp = node.get_clock().now().to_msg()
    msg.action = int(action)
    msg.block_id = block_id
    msg.related_block_id = related_block_id
    msg.event_id = event_id
    msg.payload_bytes = int(payload_bytes)
    msg.retry_count = int(retry_count)
    msg.detail = detail
    publisher.publish(msg)


def publish_causal(
    node, publisher, stage: str, *, parent_block_id: str = '',
    block_id: str = '', event_id: str = '', frontier_id: str = '',
    goal_uuid: str = '', nav_status: str = '', detail: str = '',
) -> None:
    msg = CausalTrace()
    msg.run_id = str(node.get_parameter('run_id').value)
    msg.attempt_id = str(node.get_parameter('attempt_id').value)
    msg.robot_id = str(node.get_parameter('robot_id').value)
    msg.sim_time = node.get_clock().now().to_msg()
    msg.monotonic_ns = time.monotonic_ns()
    msg.stage = stage
    msg.parent_block_id = parent_block_id
    msg.block_id = block_id
    msg.event_id = event_id
    msg.frontier_id = frontier_id
    msg.goal_uuid = goal_uuid
    msg.nav_status = nav_status
    msg.detail = detail
    publisher.publish(msg)
