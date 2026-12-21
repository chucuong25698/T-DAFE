import math

from fl_dag_msgs.msg import (
    DecisionTrace, FrontierStateSnapshot, GrowthDirection, TerritorySummary,
)
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import robot_list, run_directory, stamp_to_float
from .csv_writer import CsvWriter


class TerritoryMetricsNode(Node):
    def __init__(self) -> None:
        super().__init__('territory_metrics')
        self.declare_parameter('run_id', 'debug_run')
        self.declare_parameter('output_dir', 'results')
        self.declare_parameter('robots', 'tb1,tb2,tb3')
        self.declare_parameter('overlap_radius', 1.0)
        self._run_id = str(self.get_parameter('run_id').value)
        self._robots = robot_list(self.get_parameter('robots').value)
        directory = run_directory(self.get_parameter('output_dir').value, self._run_id)
        self._writer = CsvWriter(directory / 'territory_metrics.csv', [
            'run_id', 'robot_id', 'sim_time', 'region_id', 'region_area_m2',
            'completion_frontier_count', 'cluster_count', 'dbscan_noise_count',
            'completion_cells', 'overlap_cells_with_others', 'growth_dir_x',
            'growth_dir_y', 'growth_confidence', 'last_completed_frontier_id',
            'frontier_count_in_region', 'selected_inside_other_territory',
            'max_region_influence', 'max_heading_conflict',
            'territory_overlap_ratio', 'growth_direction_separation',
            'path_overlap_available', 'path_overlap_ratio',
        ])
        self._territories = {}
        self._growth = {}
        self._traces = {}
        self._frontier_count = {robot: 0 for robot in self._robots}
        self._input_subscriptions = []
        for robot in self._robots:
            self._input_subscriptions.append(self.create_subscription(
                TerritorySummary, f'/{robot}/t_dafe/territory',
                self._on_territory, 100,
            ))
            self._input_subscriptions.append(self.create_subscription(
                GrowthDirection, f'/{robot}/t_dafe/growth_direction',
                self._on_growth, 100,
            ))
            self._input_subscriptions.append(self.create_subscription(
                DecisionTrace, f'/{robot}/t_dafe/decision_trace',
                self._on_trace, 200,
            ))
            self._input_subscriptions.append(self.create_subscription(
                FrontierStateSnapshot, f'/{robot}/fl_dag/frontier_states',
                lambda msg, r=robot: self._on_state(r, msg), 20,
            ))

    def _on_state(self, robot: str, msg: FrontierStateSnapshot) -> None:
        self._frontier_count[robot] = len(msg.frontiers)

    def _on_growth(self, msg: GrowthDirection) -> None:
        self._growth[msg.robot_id] = msg

    def _on_trace(self, msg: DecisionTrace) -> None:
        if msg.selected:
            self._traces[msg.robot_id] = msg

    def _overlap_cells(self, msg: TerritorySummary) -> int:
        radius = float(self.get_parameter('overlap_radius').value)
        count = 0
        for other_id, other in self._territories.items():
            if other_id == msg.robot_id:
                continue
            for point in msg.influence_centers:
                if any(
                    math.hypot(point.x - other_point.x, point.y - other_point.y) <= radius
                    for other_point in other.influence_centers
                ):
                    count += 1
        return count

    def _on_territory(self, msg: TerritorySummary) -> None:
        self._territories[msg.robot_id] = msg
        growth = self._growth.get(msg.robot_id)
        trace = self._traces.get(msg.robot_id)
        overlap_cells = self._overlap_cells(msg)
        growth_separations = []
        if growth and growth.confidence > 0.0:
            norm = math.hypot(growth.direction.x, growth.direction.y)
            if norm > 0.0:
                for other_id, other in self._growth.items():
                    if other_id == msg.robot_id or other.confidence <= 0.0:
                        continue
                    other_norm = math.hypot(other.direction.x, other.direction.y)
                    if other_norm <= 0.0:
                        continue
                    cosine = (
                        growth.direction.x * other.direction.x +
                        growth.direction.y * other.direction.y
                    ) / (norm * other_norm)
                    growth_separations.append(1.0 - abs(max(-1.0, min(1.0, cosine))))
        self._writer.write({
            'run_id': self._run_id,
            'robot_id': msg.robot_id,
            'sim_time': stamp_to_float(msg.timestamp),
            'region_id': msg.region_id,
            'region_area_m2': msg.area_m2,
            'completion_frontier_count': msg.completion_frontier_count,
            'cluster_count': msg.cluster_count,
            'dbscan_noise_count': msg.dbscan_noise_count,
            'completion_cells': msg.completion_cell_count,
            'overlap_cells_with_others': overlap_cells,
            'growth_dir_x': growth.direction.x if growth else 0.0,
            'growth_dir_y': growth.direction.y if growth else 0.0,
            'growth_confidence': growth.confidence if growth else 0.0,
            'last_completed_frontier_id': (
                growth.last_completed_frontier_id if growth else ''
            ),
            'frontier_count_in_region': self._frontier_count.get(msg.robot_id, 0),
            'selected_inside_other_territory': int(
                bool(trace and trace.selected and trace.region_penalty > 0.5)
            ),
            'max_region_influence': trace.region_penalty if trace else 0.0,
            'max_heading_conflict': trace.heading_penalty if trace else 0.0,
            'territory_overlap_ratio': (
                overlap_cells / max(int(msg.completion_cell_count), 1)
            ),
            'growth_direction_separation': (
                sum(growth_separations) / len(growth_separations)
                if growth_separations else 0.0
            ),
            'path_overlap_available': int(trace.path_overlap_available) if trace else 0,
            'path_overlap_ratio': trace.path_overlap_ratio if trace else 0.0,
        })

    def destroy_node(self):
        self._writer.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TerritoryMetricsNode()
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
