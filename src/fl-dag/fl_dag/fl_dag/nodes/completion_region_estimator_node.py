from geometry_msgs.msg import Point
from fl_dag.core import build_territory_regions
from fl_dag_msgs.msg import FrontierStateSnapshot, TerritorySummary
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import RELIABLE_QOS, STATE_QOS


def _robots(value: str):
    return [item.strip() for item in str(value).split(',') if item.strip()]


class CompletionRegionEstimatorNode(Node):
    def __init__(self) -> None:
        super().__init__('completion_region_estimator')
        self.declare_parameter('robot_id', 'tb1')
        self.declare_parameter('robots', '')
        self.declare_parameter('state_topic', 'fl_dag/frontier_states')
        self.declare_parameter('territory_topic', 't_dafe/territory')
        self.declare_parameter('territory_update_period', 3.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('region_sigma', 2.0)
        self.declare_parameter('dbscan_epsilon_r', 2.0)
        self.declare_parameter('dbscan_min_pts', 3)

        self._frontiers = []
        self._publisher = self.create_publisher(
            TerritorySummary,
            str(self.get_parameter('territory_topic').value),
            RELIABLE_QOS,
        )
        self.create_subscription(
            FrontierStateSnapshot,
            str(self.get_parameter('state_topic').value),
            self._on_snapshot,
            STATE_QOS,
        )
        self.create_timer(
            float(self.get_parameter('territory_update_period').value),
            self._publish_regions,
        )

    def _on_snapshot(self, msg: FrontierStateSnapshot) -> None:
        self._frontiers = list(msg.frontiers)
        self._publish_regions()

    def _robot_ids(self):
        configured = _robots(self.get_parameter('robots').value)
        if configured:
            return configured
        return [str(self.get_parameter('robot_id').value)]

    def _publish_regions(self) -> None:
        regions = build_territory_regions(
            self._frontiers,
            self._robot_ids(),
            float(self.get_parameter('region_sigma').value),
            float(self.get_parameter('dbscan_epsilon_r').value),
            int(self.get_parameter('dbscan_min_pts').value),
        )
        stamp = self.get_clock().now().to_msg()
        frame_id = str(self.get_parameter('map_frame').value)
        for robot_id, region in regions.items():
            msg = TerritorySummary()
            msg.robot_id = robot_id
            msg.timestamp = stamp
            msg.frame_id = frame_id
            msg.region_id = f'{robot_id}_completion_region'
            msg.representation_type = TerritorySummary.REPRESENTATION_INFLUENCE_FIELD
            msg.area_m2 = float(region.area_m2)
            msg.influence_centers = [
                Point(x=center.x, y=center.y, z=0.0) for center in region.centers
            ]
            msg.completion_cell_count = len(region.centers)
            msg.completion_frontier_count = len(region.centers)
            msg.cluster_count = int(region.cluster_count)
            msg.dbscan_noise_count = int(region.dbscan_noise_count)
            msg.region_sigma = float(region.region_sigma)
            msg.dbscan_epsilon_r = float(region.dbscan_epsilon_r)
            msg.dbscan_min_pts = int(region.dbscan_min_pts)
            msg.confidence = float(region.confidence)
            msg.supporting_event_ids = [
                center.event_id for center in region.centers
                if center.event_id
            ]
            msg.supporting_block_ids = sorted({
                center.block_id for center in region.centers if center.block_id
            })
            msg.completed_frontier_ids = [center.frontier_id for center in region.centers]
            self._publisher.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CompletionRegionEstimatorNode()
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
