import copy
import uuid

from fl_dag.core import is_disk_fully_known, normalized_frame
from fl_dag_msgs.msg import FrontierEntity, FrontierEvent, FrontierStateSnapshot
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.time import Time
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_geometry_msgs import do_transform_pose_stamped
from tf2_ros import Buffer, TransformException, TransformListener

from .common import EVENT_QOS, MAP_QOS, STATE_QOS


class FrontierFreeSpaceValidatorNode(Node):
    """Complete non-terminal frontiers whose surrounding disk has no unknown."""

    def __init__(self) -> None:
        super().__init__('frontier_free_space_validator')
        self.declare_parameter('robot_id', 'tb1')
        self.declare_parameter('map_topic', 'map')
        self.declare_parameter('state_topic', 'fl_dag/frontier_states')
        self.declare_parameter('event_topic', 'fl_dag/events/raw')
        self.declare_parameter('validation_period_s', 0.25)
        self.declare_parameter('free_space_filter_enabled', True)
        self.declare_parameter('free_space_radius_cells', 10)

        self._robot_id = str(self.get_parameter('robot_id').value)
        self._map = None
        self._snapshot = None
        self._pending_completions = set()
        self._sequence = 0
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._publisher = self.create_publisher(
            FrontierEvent,
            str(self.get_parameter('event_topic').value),
            EVENT_QOS,
        )
        self.create_subscription(
            OccupancyGrid,
            str(self.get_parameter('map_topic').value),
            self._on_map,
            MAP_QOS,
        )
        self.create_subscription(
            FrontierStateSnapshot,
            str(self.get_parameter('state_topic').value),
            self._on_snapshot,
            STATE_QOS,
        )
        self.create_timer(
            max(0.1, float(self.get_parameter('validation_period_s').value)),
            self._validate,
        )

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map = msg
        self._validate()

    def _on_snapshot(self, msg: FrontierStateSnapshot) -> None:
        self._snapshot = msg
        not_completed_ids = {
            frontier.frontier_id for frontier in msg.frontiers
            if frontier.current_state != FrontierEntity.COMPLETED
        }
        self._pending_completions.intersection_update(not_completed_ids)
        self._validate()

    def _frontier_point_in_map(self, frontier: FrontierEntity):
        if self._map is None:
            return None
        map_frame = self._map.header.frame_id
        source_frame = frontier.pose.header.frame_id or map_frame
        if normalized_frame(source_frame) == normalized_frame(map_frame):
            return (
                float(frontier.pose.pose.position.x),
                float(frontier.pose.pose.position.y),
                map_frame,
            )

        pose = copy.deepcopy(frontier.pose)
        pose.header.frame_id = source_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        try:
            transform = self._tf_buffer.lookup_transform(
                map_frame, source_frame, Time()
            )
        except TransformException as exc:
            self.get_logger().debug(
                f'Skip free-space validation for {frontier.frontier_id}: '
                f'no TF {map_frame} <- {source_frame}: {exc}'
            )
            return None
        localized = do_transform_pose_stamped(pose, transform)
        return (
            float(localized.pose.position.x),
            float(localized.pose.position.y),
            map_frame,
        )

    def _is_fully_known(self, frontier: FrontierEntity) -> bool:
        if (
            not bool(self.get_parameter('free_space_filter_enabled').value) or
            self._map is None
        ):
            return False
        point = self._frontier_point_in_map(frontier)
        if point is None:
            return False
        x, y, frame_id = point
        return is_disk_fully_known(
            self._map,
            x,
            y,
            frame_id,
            int(self.get_parameter('free_space_radius_cells').value),
        )

    def _completion_event(self, frontier: FrontierEntity) -> FrontierEvent:
        self._sequence += 1
        event = FrontierEvent()
        event.event_id = str(uuid.uuid4())
        event.event_type = FrontierEvent.TYPE_COMPLETED
        event.frontier_id = frontier.frontier_id
        event.robot_id = self._robot_id
        event.timestamp = self.get_clock().now().to_msg()
        event.parent_ids = (
            [frontier.last_event_id] if frontier.last_event_id else []
        )
        event.confidence = frontier.confidence
        event.state_after_event = FrontierEntity.COMPLETED
        event.pose_x = frontier.pose.pose.position.x
        event.pose_y = frontier.pose.pose.position.y
        event.pose_frame_id = frontier.pose.header.frame_id
        event.local_sequence = self._sequence
        event.is_replayed = False
        event.cause_event_id = frontier.last_event_id
        return event

    def _validate(self) -> None:
        if self._snapshot is None or self._map is None:
            return
        for frontier in self._snapshot.frontiers:
            if (
                (
                    frontier.is_terminal and
                    frontier.current_state != FrontierEntity.INVALIDATED
                ) or
                frontier.frontier_id in self._pending_completions or
                not self._is_fully_known(frontier)
            ):
                continue
            self._publisher.publish(self._completion_event(frontier))
            self._pending_completions.add(frontier.frontier_id)
            self.get_logger().info(
                f'Completed fully-known frontier {frontier.frontier_id}: '
                f'radius={self.get_parameter("free_space_radius_cells").value} cells'
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FrontierFreeSpaceValidatorNode()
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
