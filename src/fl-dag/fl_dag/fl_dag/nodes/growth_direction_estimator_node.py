from fl_dag.core import build_territory_regions, estimate_growth_vectors
from fl_dag_msgs.msg import FrontierStateSnapshot, GrowthDirection
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import RELIABLE_QOS, STATE_QOS


def _robots(value: str):
    return [item.strip() for item in str(value).split(',') if item.strip()]


class GrowthDirectionEstimatorNode(Node):
    def __init__(self) -> None:
        super().__init__('growth_direction_estimator')
        self.declare_parameter('robot_id', 'tb1')
        self.declare_parameter('robots', '')
        self.declare_parameter('state_topic', 'fl_dag/frontier_states')
        self.declare_parameter('growth_topic', 't_dafe/growth_direction')
        self.declare_parameter('territory_update_period', 3.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('region_sigma', 2.0)
        self.declare_parameter('dbscan_epsilon_r', 2.0)
        self.declare_parameter('dbscan_min_pts', 3)
        self.declare_parameter('growth_window_m', 4)
        self.declare_parameter('growth_time_decay_tau', 60.0)

        self._frontiers = []
        self._completion_order = {}
        self._next_order = 0
        self._publisher = self.create_publisher(
            GrowthDirection,
            str(self.get_parameter('growth_topic').value),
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
            self._publish_growth,
        )

    def _robot_ids(self):
        configured = _robots(self.get_parameter('robots').value)
        if configured:
            return configured
        return [str(self.get_parameter('robot_id').value)]

    def _on_snapshot(self, msg: FrontierStateSnapshot) -> None:
        self._frontiers = list(msg.frontiers)
        for frontier in self._frontiers:
            if not frontier.completed_by or not frontier.frontier_id:
                continue
            key = (frontier.completed_by, frontier.frontier_id)
            if key not in self._completion_order:
                self._completion_order[key] = self._next_order
                self._next_order += 1
        self._publish_growth()

    def _publish_growth(self) -> None:
        regions = build_territory_regions(
            self._frontiers,
            self._robot_ids(),
            float(self.get_parameter('region_sigma').value),
            float(self.get_parameter('dbscan_epsilon_r').value),
            int(self.get_parameter('dbscan_min_pts').value),
        )
        for robot_id, region in regions.items():
            for center in region.centers:
                center.order = self._completion_order.get(
                    (robot_id, center.frontier_id), center.order
                )
            region.centers.sort(key=lambda item: (item.order, item.frontier_id))
        growth = estimate_growth_vectors(
            regions,
            int(self.get_parameter('growth_window_m').value),
            float(self.get_parameter('growth_time_decay_tau').value),
        )
        stamp = self.get_clock().now().to_msg()
        frame_id = str(self.get_parameter('map_frame').value)
        for robot_id, vector in growth.items():
            msg = GrowthDirection()
            msg.robot_id = robot_id
            msg.timestamp = stamp
            msg.frame_id = frame_id
            msg.direction.x = float(vector.direction[0])
            msg.direction.y = float(vector.direction[1])
            msg.origin.x = float(vector.origin[0])
            msg.origin.y = float(vector.origin[1])
            msg.confidence = float(vector.confidence)
            msg.window_frontier_count = len(vector.supporting_frontier_ids)
            msg.time_decay_tau = float(self.get_parameter('growth_time_decay_tau').value)
            msg.last_completed_frontier_id = vector.last_frontier_id
            msg.supporting_frontier_ids = list(vector.supporting_frontier_ids)
            self._publisher.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GrowthDirectionEstimatorNode()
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
