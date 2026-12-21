import copy

from fl_dag_msgs.msg import CausalTrace, DAGBlock, FrontierEvent, SyncTrace
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import EVENT_QOS, RELIABLE_QOS, publish_causal, publish_trace


class DAGEventReplayNode(Node):
    def __init__(self) -> None:
        super().__init__('dag_event_replay')
        self.declare_parameter('robot_id', 'tb1')
        self.declare_parameter('run_id', '')
        self.declare_parameter('attempt_id', 'attempt_001')
        self.declare_parameter('raw_event_topic', 'fl_dag/events/raw')
        self.declare_parameter('ready_block_topic', 'fl_dag/blocks/ready')
        self.declare_parameter('applied_event_topic', 'fl_dag/events/applied')
        self.declare_parameter('trace_topic', 'fl_dag/sync_trace')

        self._robot_id = str(self.get_parameter('robot_id').value)
        self._seen_events = set()
        self._publisher = self.create_publisher(
            FrontierEvent,
            str(self.get_parameter('applied_event_topic').value),
            EVENT_QOS,
        )
        self._trace = self.create_publisher(
            SyncTrace, str(self.get_parameter('trace_topic').value), RELIABLE_QOS
        )
        self._causal = self.create_publisher(CausalTrace, 'fl_dag/causal_trace', RELIABLE_QOS)
        self.create_subscription(
            FrontierEvent, str(self.get_parameter('raw_event_topic').value),
            self._on_local_event, EVENT_QOS,
        )
        self.create_subscription(
            DAGBlock, str(self.get_parameter('ready_block_topic').value),
            self._on_ready_block, RELIABLE_QOS,
        )

    def _publish_once(self, event: FrontierEvent, block_id: str, replayed: bool) -> None:
        if event.event_id in self._seen_events:
            return
        output = copy.deepcopy(event)
        output.is_replayed = replayed
        output.source_block_id = block_id
        self._seen_events.add(output.event_id)
        publish_trace(
            self, self._trace, SyncTrace.REPLAYED,
            block_id=block_id, event_id=output.event_id,
            detail='remote' if replayed else 'local',
        )
        publish_causal(
            self, self._causal, 'REPLAYED' if replayed else 'LOCAL_APPLIED',
            block_id=block_id, event_id=output.event_id,
            frontier_id=output.frontier_id,
            detail=f'event_type={int(output.event_type)}',
        )
        self._publisher.publish(output)

    def _on_local_event(self, event: FrontierEvent) -> None:
        if event.robot_id == self._robot_id:
            self._publish_once(event, '', False)

    def _on_ready_block(self, block: DAGBlock) -> None:
        for event in block.events:
            self._publish_once(event, block.block_id, block.robot_id != self._robot_id)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DAGEventReplayNode()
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
