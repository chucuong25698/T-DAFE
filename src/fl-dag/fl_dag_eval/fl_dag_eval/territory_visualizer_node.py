import hashlib
import math

from fl_dag_msgs.msg import (
    DecisionTrace, FrontierEntity, FrontierStateSnapshot, GrowthDirection,
    TerritorySummary,
)
from geometry_msgs.msg import Point
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray

from .common import robot_list


MARKER_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
)


PALETTE = {
    'tb1': (1.0, 0.1, 0.1),
    'tb2': (0.1, 0.35, 1.0),
    'tb3': (0.1, 0.8, 0.25),
}


def _stable_id(*parts) -> int:
    digest = hashlib.sha1('|'.join(str(part) for part in parts).encode('utf-8')).hexdigest()
    return int(digest[:8], 16) % 2147483647


def _color(robot_id: str):
    if robot_id in PALETTE:
        return PALETTE[robot_id]
    unit = (_stable_id(robot_id) % 360) / 360.0
    return (
        0.5 + 0.5 * math.sin(2.0 * math.pi * unit),
        0.5 + 0.5 * math.sin(2.0 * math.pi * (unit + 0.33)),
        0.5 + 0.5 * math.sin(2.0 * math.pi * (unit + 0.66)),
    )


class TerritoryVisualizerNode(Node):
    def __init__(self) -> None:
        super().__init__('territory_visualizer')
        self.declare_parameter('robots', 'tb1,tb2,tb3')
        self.declare_parameter('fixed_frame', 'map')
        self.declare_parameter('territory_marker_topic', '/fl_dag/territory_markers')
        self.declare_parameter('frontier_cost_marker_topic', '/fl_dag/frontier_cost_markers')
        self.declare_parameter('territory_viz_period', 0.75)
        self.declare_parameter('territory_region_threshold', 0.15)
        self.declare_parameter('territory_region_grid_resolution', 0.25)
        self.declare_parameter('territory_arrow_length', 1.2)
        self.declare_parameter('penalty_marker_scale_min', 0.08)
        self.declare_parameter('penalty_marker_scale_max', 0.35)
        self.declare_parameter('penalty_label_enabled', True)

        self._robots = robot_list(self.get_parameter('robots').value)
        self._frontiers = {}
        self._territories = {}
        self._growth = {}
        self._traces = {}
        self._territory_pub = self.create_publisher(
            MarkerArray,
            str(self.get_parameter('territory_marker_topic').value),
            MARKER_QOS,
        )
        self._cost_pub = self.create_publisher(
            MarkerArray,
            str(self.get_parameter('frontier_cost_marker_topic').value),
            MARKER_QOS,
        )
        self._input_subscriptions = []
        for robot in self._robots:
            self._input_subscriptions.append(self.create_subscription(
                FrontierStateSnapshot, f'/{robot}/fl_dag/frontier_states',
                self._on_state, 20,
            ))
            self._input_subscriptions.append(self.create_subscription(
                TerritorySummary, f'/{robot}/t_dafe/territory',
                self._on_territory, 50,
            ))
            self._input_subscriptions.append(self.create_subscription(
                GrowthDirection, f'/{robot}/t_dafe/growth_direction',
                self._on_growth, 50,
            ))
            self._input_subscriptions.append(self.create_subscription(
                DecisionTrace, f'/{robot}/t_dafe/decision_trace',
                self._on_trace, 200,
            ))
        self.create_timer(float(self.get_parameter('territory_viz_period').value), self._publish)

    def _frame(self) -> str:
        return str(self.get_parameter('fixed_frame').value)

    def _new_marker(self, namespace: str, marker_id: int, marker_type: int) -> Marker:
        marker = Marker()
        marker.header.frame_id = self._frame()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = namespace
        marker.id = int(marker_id)
        marker.type = int(marker_type)
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

    def _delete_all(self) -> Marker:
        marker = Marker()
        marker.header.frame_id = self._frame()
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.action = Marker.DELETEALL
        return marker

    def _on_state(self, msg: FrontierStateSnapshot) -> None:
        for frontier in msg.frontiers:
            self._frontiers[frontier.frontier_id] = frontier

    def _on_territory(self, msg: TerritorySummary) -> None:
        self._territories[msg.robot_id] = msg

    def _on_growth(self, msg: GrowthDirection) -> None:
        self._growth[msg.robot_id] = msg

    def _on_trace(self, msg: DecisionTrace) -> None:
        self._traces[msg.frontier_id] = msg

    @staticmethod
    def _frontier_point(frontier: FrontierEntity) -> Point:
        point = Point()
        point.x = frontier.pose.pose.position.x
        point.y = frontier.pose.pose.position.y
        point.z = 0.05
        return point

    def _completed_by_robot(self, robot_id: str):
        return sorted(
            [
                frontier for frontier in self._frontiers.values()
                if frontier.current_state == FrontierEntity.COMPLETED and
                (frontier.completed_by or frontier.created_by) == robot_id
            ],
            key=lambda frontier: frontier.frontier_id,
        )

    def _add_completed_points(self, markers, robot_id: str) -> None:
        frontiers = self._completed_by_robot(robot_id)
        if not frontiers:
            return
        r, g, b = _color(robot_id)
        marker = self._new_marker(
            f'completed_points_{robot_id}',
            _stable_id('completed_points', robot_id),
            Marker.SPHERE_LIST,
        )
        marker.scale.x = marker.scale.y = marker.scale.z = 0.18
        marker.color.r = r
        marker.color.g = g
        marker.color.b = b
        marker.color.a = 0.9
        marker.points = [self._frontier_point(frontier) for frontier in frontiers]
        markers.append(marker)

        chain = self._new_marker(
            f'completion_chain_{robot_id}',
            _stable_id('completion_chain', robot_id),
            Marker.LINE_STRIP,
        )
        chain.scale.x = 0.045
        chain.color.r = r
        chain.color.g = g
        chain.color.b = b
        chain.color.a = 0.75
        chain.points = [self._frontier_point(frontier) for frontier in frontiers]
        markers.append(chain)

    def _influence(self, point: Point, territory: TerritorySummary) -> float:
        if not territory.influence_centers or territory.region_sigma <= 0.0:
            return 0.0
        sigma2 = 2.0 * territory.region_sigma * territory.region_sigma
        return max(
            math.exp(-((point.x - center.x) ** 2 + (point.y - center.y) ** 2) / sigma2)
            for center in territory.influence_centers
        )

    def _add_region(self, markers, territory: TerritorySummary) -> None:
        if not territory.influence_centers:
            return
        robot_id = territory.robot_id
        r, g, b = _color(robot_id)
        resolution = max(float(self.get_parameter('territory_region_grid_resolution').value), 0.05)
        threshold = float(self.get_parameter('territory_region_threshold').value)
        xs = [point.x for point in territory.influence_centers]
        ys = [point.y for point in territory.influence_centers]
        margin = max(float(territory.region_sigma), resolution)
        min_x, max_x = min(xs) - margin, max(xs) + margin
        min_y, max_y = min(ys) - margin, max(ys) + margin
        cells = []
        x = min_x
        while x <= max_x:
            y = min_y
            while y <= max_y:
                point = Point(x=x, y=y, z=0.01)
                if self._influence(point, territory) > threshold:
                    cells.append(point)
                y += resolution
            x += resolution
        marker = self._new_marker(
            f'completion_region_{robot_id}',
            _stable_id('completion_region', robot_id),
            Marker.CUBE_LIST,
        )
        marker.scale.x = marker.scale.y = resolution
        marker.scale.z = 0.02
        marker.color.r = r
        marker.color.g = g
        marker.color.b = b
        marker.color.a = 0.18
        marker.points = cells[:2000]
        markers.append(marker)

        if len(territory.influence_centers) >= 2:
            boundary = self._new_marker(
                f'region_boundary_{robot_id}',
                _stable_id('region_boundary', robot_id),
                Marker.LINE_STRIP,
            )
            boundary.scale.x = 0.03
            boundary.color.r = r
            boundary.color.g = g
            boundary.color.b = b
            boundary.color.a = 0.45
            boundary.points = list(territory.influence_centers) + [territory.influence_centers[0]]
            markers.append(boundary)

    def _add_growth(self, markers, growth: GrowthDirection) -> None:
        if growth.confidence <= 0.0:
            return
        robot_id = growth.robot_id
        r, g, b = _color(robot_id)
        length = float(self.get_parameter('territory_arrow_length').value)
        start = Point(x=growth.origin.x, y=growth.origin.y, z=0.12)
        end = Point(
            x=growth.origin.x + length * growth.direction.x,
            y=growth.origin.y + length * growth.direction.y,
            z=0.12,
        )
        marker = self._new_marker(
            f'growth_direction_{robot_id}',
            _stable_id('growth_direction', robot_id),
            Marker.ARROW,
        )
        marker.scale.x = 0.05
        marker.scale.y = 0.12
        marker.scale.z = 0.12
        marker.color.r = r
        marker.color.g = g
        marker.color.b = b
        marker.color.a = 0.95
        marker.points = [start, end]
        markers.append(marker)

    def _build_territory_markers(self) -> MarkerArray:
        output = MarkerArray()
        output.markers.append(self._delete_all())
        for robot_id in self._robots:
            self._add_completed_points(output.markers, robot_id)
        for territory in self._territories.values():
            self._add_region(output.markers, territory)
        for growth in self._growth.values():
            self._add_growth(output.markers, growth)
        return output

    def _build_cost_markers(self) -> MarkerArray:
        output = MarkerArray()
        output.markers.append(self._delete_all())
        min_scale = float(self.get_parameter('penalty_marker_scale_min').value)
        max_scale = float(self.get_parameter('penalty_marker_scale_max').value)
        labels = bool(self.get_parameter('penalty_label_enabled').value)
        for frontier_id, trace in sorted(self._traces.items()):
            frontier = self._frontiers.get(frontier_id)
            pose = frontier.pose.pose if frontier else trace.goal_pose.pose
            total = min(max(trace.region_penalty + trace.heading_penalty + trace.path_overlap_penalty, 0.0), 1.0)
            marker = self._new_marker(
                'territory_penalty_frontiers',
                _stable_id('penalty', trace.robot_id, frontier_id),
                Marker.SPHERE,
            )
            marker.pose = pose
            marker.pose.position.z = 0.1
            scale = min_scale + (max_scale - min_scale) * total
            marker.scale.x = marker.scale.y = marker.scale.z = scale
            marker.color.r = 1.0
            marker.color.g = max(0.0, 1.0 - total)
            marker.color.b = 0.05
            marker.color.a = 0.35 + 0.55 * total
            output.markers.append(marker)
            if labels:
                label = self._new_marker(
                    'territory_penalty_labels',
                    _stable_id('penalty_label', trace.robot_id, frontier_id),
                    Marker.TEXT_VIEW_FACING,
                )
                label.pose = pose
                label.pose.position.z = 0.45
                label.scale.z = 0.18
                label.color.r = label.color.g = label.color.b = 1.0
                label.color.a = 0.95
                label.text = (
                    f'{frontier_id}\n'
                    f'region={trace.region_penalty:.2f}\n'
                    f'heading={trace.heading_penalty:.2f}\n'
                    f'total={total:.2f}'
                )
                output.markers.append(label)
        return output

    def _publish(self) -> None:
        self._territory_pub.publish(self._build_territory_markers())
        self._cost_pub.publish(self._build_cost_markers())


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TerritoryVisualizerNode()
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
