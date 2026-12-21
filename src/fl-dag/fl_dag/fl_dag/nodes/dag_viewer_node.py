import copy

from fl_dag_msgs.msg import FrontierEntity, FrontierStateSnapshot
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

from .common import RELIABLE_QOS, STATE_QOS


class DAGViewerNode(Node):
    def __init__(self) -> None:
        super().__init__('dag_viewer')
        self.declare_parameter('state_topic', 'fl_dag/frontier_states')
        self.declare_parameter('marker_topic', 'fl_dag/markers')
        self._publisher = self.create_publisher(
            MarkerArray, str(self.get_parameter('marker_topic').value), RELIABLE_QOS
        )
        self.create_subscription(
            FrontierStateSnapshot,
            str(self.get_parameter('state_topic').value),
            self._on_snapshot,
            STATE_QOS,
        )

    def _on_snapshot(self, snapshot: FrontierStateSnapshot) -> None:
        output = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        output.markers.append(clear)
        for index, frontier in enumerate(snapshot.frontiers):
            marker = Marker()
            marker.header = frontier.pose.header
            marker.ns = 'fl_dag_frontiers'
            marker.id = index
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose = copy.deepcopy(frontier.pose.pose)
            marker.scale.x = marker.scale.y = marker.scale.z = 0.25
            marker.color.a = 0.8
            if frontier.current_state == FrontierEntity.COMPLETED:
                marker.color.r = 1.0
                marker.color.a = 0.95
            elif frontier.current_state == FrontierEntity.INVALIDATED:
                marker.color.r = 1.0
                marker.color.g = 0.45
            elif frontier.current_state == FrontierEntity.EXPIRED:
                marker.color.r = 0.5
                marker.color.g = 0.5
                marker.color.b = 0.5
            elif frontier.current_state in {
                FrontierEntity.SELECTED, FrontierEntity.RESERVED,
                FrontierEntity.IN_PROGRESS,
            }:
                marker.color.b = 1.0
            else:
                marker.color.g = 1.0
            output.markers.append(marker)
        self._publisher.publish(output)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DAGViewerNode()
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
