import uuid

from fl_dag.core import is_disk_fully_known
from fl_dag_msgs.msg import FrontierEntity, FrontierEvent, FrontierObservation, SelectorDecision
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import EVENT_QOS, MAP_QOS, OBSERVATION_QOS, RELIABLE_QOS


class FrontierLifecycleNode(Node):
    def __init__(self) -> None:
        super().__init__('frontier_lifecycle')
        self.declare_parameter('robot_id', 'tb1')
        self.declare_parameter('observation_topic', 'fl_dag/frontier_observations')
        self.declare_parameter('decision_topic', 'fl_dag/selector_decisions')
        self.declare_parameter('event_topic', 'fl_dag/events/raw')
        self.declare_parameter('map_topic', 'map')
        self.declare_parameter('free_space_filter_enabled', True)
        self.declare_parameter('free_space_radius_cells', 10)

        self._robot_id = str(self.get_parameter('robot_id').value)
        self._sequence = 0
        self._last_event = {}
        self._pose = {}
        self._map = None
        self._publisher = self.create_publisher(
            FrontierEvent, str(self.get_parameter('event_topic').value), EVENT_QOS
        )
        self.create_subscription(
            FrontierObservation,
            str(self.get_parameter('observation_topic').value),
            self._on_observation,
            OBSERVATION_QOS,
        )
        self.create_subscription(
            SelectorDecision,
            str(self.get_parameter('decision_topic').value),
            self._on_decision,
            RELIABLE_QOS,
        )
        self.create_subscription(
            OccupancyGrid,
            str(self.get_parameter('map_topic').value),
            self._on_map,
            MAP_QOS,
        )

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map = msg

    def _is_fully_known(self, msg: FrontierObservation) -> bool:
        if (
            not bool(self.get_parameter('free_space_filter_enabled').value) or
            self._map is None
        ):
            return False
        return is_disk_fully_known(
            self._map,
            msg.centroid.x,
            msg.centroid.y,
            msg.header.frame_id,
            int(self.get_parameter('free_space_radius_cells').value),
        )

    def _new_event(
        self,
        frontier_id: str,
        event_type: int,
        state: int,
        pose_x: float,
        pose_y: float,
        frame_id: str,
        confidence: float = 1.0,
        cause_event_id: str = '',
    ) -> FrontierEvent:
        self._sequence += 1
        event = FrontierEvent()
        event.event_id = str(uuid.uuid4())
        event.event_type = int(event_type)
        event.frontier_id = frontier_id
        event.robot_id = self._robot_id
        event.timestamp = self.get_clock().now().to_msg()
        parent = self._last_event.get(frontier_id)
        event.parent_ids = [parent] if parent else []
        event.confidence = float(confidence)
        event.state_after_event = int(state)
        event.pose_x = float(pose_x)
        event.pose_y = float(pose_y)
        event.pose_frame_id = frame_id
        event.local_sequence = self._sequence
        event.is_replayed = False
        event.cause_event_id = cause_event_id
        self._last_event[frontier_id] = event.event_id
        self._publisher.publish(event)
        return event

    def _on_observation(self, msg: FrontierObservation) -> None:
        self._pose[msg.frontier_id] = (
            msg.centroid.x, msg.centroid.y, msg.header.frame_id, msg.confidence,
        )
        if msg.observation_type == FrontierObservation.OBSERVED:
            observed = self._new_event(
                msg.frontier_id, FrontierEvent.TYPE_OBSERVED, FrontierEntity.OBSERVED,
                msg.centroid.x, msg.centroid.y, msg.header.frame_id, msg.confidence,
            )
            self._new_event(
                msg.frontier_id,
                FrontierEvent.TYPE_PROMOTED_CANDIDATE,
                FrontierEntity.CANDIDATE,
                msg.centroid.x,
                msg.centroid.y,
                msg.header.frame_id,
                msg.confidence,
                observed.event_id,
            )
        elif self._is_fully_known(msg):
            self._new_event(
                msg.frontier_id, FrontierEvent.TYPE_COMPLETED,
                FrontierEntity.COMPLETED, msg.centroid.x, msg.centroid.y,
                msg.header.frame_id, msg.confidence,
            )
            self.get_logger().info(
                f'Completed disappeared fully-known frontier {msg.frontier_id}: '
                f'radius={self.get_parameter("free_space_radius_cells").value} cells'
            )
        else:
            self._new_event(
                msg.frontier_id, FrontierEvent.TYPE_INVALIDATED,
                FrontierEntity.INVALIDATED, msg.centroid.x, msg.centroid.y,
                msg.header.frame_id, msg.confidence,
            )

    def _on_decision(self, msg: SelectorDecision) -> None:
        mapping = {
            SelectorDecision.SELECTED: (FrontierEvent.TYPE_SELECTED, FrontierEntity.SELECTED),
            SelectorDecision.STARTED: (FrontierEvent.TYPE_STARTED, FrontierEntity.IN_PROGRESS),
            SelectorDecision.COMPLETED: (FrontierEvent.TYPE_COMPLETED, FrontierEntity.COMPLETED),
            SelectorDecision.FAILED: (FrontierEvent.TYPE_FAILED, FrontierEntity.FAILED),
            SelectorDecision.RELEASED: (FrontierEvent.TYPE_RELEASED, FrontierEntity.RELEASED),
            SelectorDecision.CANCELLED_STALE: (
                FrontierEvent.TYPE_CANCELLED_STALE, FrontierEntity.CANCELLED_STALE,
            ),
        }
        if msg.decision_type not in mapping:
            return
        event_type, state = mapping[msg.decision_type]
        pose = msg.goal_pose.pose.position
        fallback = self._pose.get(
            msg.frontier_id,
            (pose.x, pose.y, msg.goal_pose.header.frame_id, 1.0),
        )
        self._new_event(
            msg.frontier_id, event_type, state,
            pose.x if msg.goal_pose.header.frame_id else fallback[0],
            pose.y if msg.goal_pose.header.frame_id else fallback[1],
            msg.goal_pose.header.frame_id or fallback[2],
            fallback[3], msg.cause_event_id,
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FrontierLifecycleNode()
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
