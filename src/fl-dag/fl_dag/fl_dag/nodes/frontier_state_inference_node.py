from fl_dag.core import FrontierStateReducer
from fl_dag_msgs.msg import CausalTrace, FrontierEntity, FrontierEvent, FrontierStateSnapshot
from fl_dag_msgs.srv import QueryFrontier
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import EVENT_QOS, RELIABLE_QOS, STATE_QOS, publish_causal


class FrontierStateInferenceNode(Node):
    def __init__(self) -> None:
        super().__init__('frontier_state_inference')
        self.declare_parameter('robot_id', 'tb1')
        self.declare_parameter('run_id', '')
        self.declare_parameter('attempt_id', 'attempt_001')
        self.declare_parameter('applied_event_topic', 'fl_dag/events/applied')
        self.declare_parameter('state_topic', 'fl_dag/frontier_states')
        self.declare_parameter('snapshot_period', 0.5)
        self.declare_parameter('stale_timeout', 120.0)
        self.declare_parameter('allow_orphan_events', False)

        self._robot_id = str(self.get_parameter('robot_id').value)
        self._reducer = FrontierStateReducer(
            allow_orphan_events=bool(self.get_parameter('allow_orphan_events').value)
        )
        self._publisher = self.create_publisher(
            FrontierStateSnapshot,
            str(self.get_parameter('state_topic').value),
            STATE_QOS,
        )
        self._causal = self.create_publisher(CausalTrace, 'fl_dag/causal_trace', RELIABLE_QOS)
        self.create_subscription(
            FrontierEvent,
            str(self.get_parameter('applied_event_topic').value),
            self._on_event,
            EVENT_QOS,
        )
        self.create_service(QueryFrontier, 'fl_dag/query_frontier', self._query)
        self.create_timer(float(self.get_parameter('snapshot_period').value), self._publish)

    def _on_event(self, event: FrontierEvent) -> None:
        accepted, reason = self._reducer.apply(event)
        if not accepted and reason != 'duplicate_event':
            self.get_logger().debug(f'Rejected event {event.event_id}: {reason}')
        if accepted:
            publish_causal(
                self, self._causal, 'REDUCER_APPLIED',
                block_id=event.source_block_id, event_id=event.event_id,
                frontier_id=event.frontier_id,
                detail=f'event_type={int(event.event_type)}',
            )
            self._publish(event)

    def _to_msg(self, record) -> FrontierEntity:
        msg = FrontierEntity()
        msg.frontier_id = record.frontier_id
        msg.pose.header.frame_id = record.pose_frame_id
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = record.pose_x
        msg.pose.pose.position.y = record.pose_y
        msg.pose.pose.orientation.w = 1.0
        msg.created_by = record.created_by
        msg.selected_by = record.selected_by
        msg.released_by = record.released_by
        msg.completed_by = record.completed_by
        msg.confidence = record.confidence
        msg.current_state = int(record.current_state)
        msg.history_event_ids = list(record.history_event_ids)
        msg.last_event_id = record.last_event_id
        msg.last_block_id = record.last_block_id
        msg.is_terminal = record.is_terminal
        if record.last_order:
            last_time = float(record.last_order[0]) + float(record.last_order[1]) * 1e-9
            now = self.get_clock().now().nanoseconds * 1e-9
            msg.is_stale = (
                not record.is_terminal and
                record.current_state in {
                    FrontierEntity.SELECTED,
                    FrontierEntity.RESERVED,
                    FrontierEntity.IN_PROGRESS,
                } and
                now - last_time > float(self.get_parameter('stale_timeout').value)
            )
        return msg

    def _publish(self, event: FrontierEvent | None = None) -> None:
        snapshot = FrontierStateSnapshot()
        snapshot.robot_id = self._robot_id
        snapshot.timestamp = self.get_clock().now().to_msg()
        snapshot.frontiers = [self._to_msg(record) for record in self._reducer.records()]
        snapshot.applied_event_count = self._reducer.event_count()
        snapshot.applied_block_count = len({
            frontier.last_block_id for frontier in snapshot.frontiers
            if frontier.last_block_id
        })
        publish_causal(
            self, self._causal, 'SNAPSHOT_PUBLISHED',
            block_id=event.source_block_id if event is not None else '',
            event_id=event.event_id if event is not None else '',
            frontier_id=event.frontier_id if event is not None else '',
            detail=f'frontier_count={len(snapshot.frontiers)};applied_events={snapshot.applied_event_count}',
        )
        self._publisher.publish(snapshot)

    def _query(self, request: QueryFrontier.Request, response: QueryFrontier.Response):
        record = self._reducer.get(request.frontier_id)
        response.found = record is not None
        if record is not None:
            response.frontier = self._to_msg(record)
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FrontierStateInferenceNode()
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
