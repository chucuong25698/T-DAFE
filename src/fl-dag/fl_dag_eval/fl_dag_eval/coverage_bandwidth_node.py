import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from fl_dag_msgs.msg import DAGBlock, RobotPose
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.serialization import serialize_message
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32

from .common import robot_list, run_directory
from .csv_writer import CsvWriter
from .metric_formulas import coverage_ratio
from .world_mask import build_world_mask


class CoverageBandwidthNode(Node):
    def __init__(self) -> None:
        super().__init__('coverage_bandwidth')
        self.declare_parameter('run_id', 'debug_run')
        self.declare_parameter('output_dir', 'results')
        self.declare_parameter('robots', 'tb1,tb2,tb3')
        self.declare_parameter('map_id', 'unknown')
        self.declare_parameter('sample_period', 1.0)
        self.declare_parameter('ground_truth_resolution', 0.05)
        self.declare_parameter('robot_inflation_radius', 0.18)
        self._run_id = str(self.get_parameter('run_id').value)
        self._robots = robot_list(self.get_parameter('robots').value)
        self._mask = self._load_mask()
        self._explored_free = set()
        self._dynamic_coverages = {}
        self._dag_bytes = {robot: 0 for robot in robot_list(self.get_parameter('robots').value)}
        self._recovery_bytes = {robot: 0 for robot in self._dag_bytes}
        self._map_bytes = 0
        self._pose_bytes = 0
        self._last_pose = {}
        self._distance = {robot: 0.0 for robot in self._robots}
        self._coverage_pub = self.create_publisher(
            Float32, '/evaluation/coverage_ratio', 10
        )
        directory = run_directory(self.get_parameter('output_dir').value, self._run_id)
        self._writer = CsvWriter(directory / 'exploration_metrics.csv', [
            'run_id', 'sim_time', 'explored_area_ratio', 'unknown_area_ratio',
            'coverage_mode', 'robot_count', 'explored_free_cells',
            'reachable_free_cells', 'team_distance', 'coverage_efficiency',
            'total_dag_bytes', 'total_recovery_bytes', 'total_pose_bytes',
            'total_map_bytes',
            'bandwidth_bytes_per_second',
        ])
        self._start = None
        self._input_subscriptions = []
        for robot in self._dag_bytes:
            self._input_subscriptions.append(self.create_subscription(
                OccupancyGrid, f'/{robot}/map',
                lambda msg, r=robot: self._on_map(r, msg), 10,
            ))
            self._input_subscriptions.append(self.create_subscription(
                DAGBlock, f'/{robot}/fl_dag/tx/blocks',
                lambda msg, r=robot: self._on_block(r, msg, False), 100,
            ))
            self._input_subscriptions.append(self.create_subscription(
                DAGBlock, f'/{robot}/fl_dag/tx/retransmits',
                lambda msg, r=robot: self._on_block(r, msg, True), 100,
            ))
            self._input_subscriptions.append(self.create_subscription(
                RobotPose, f'/{robot}/fl_dag/tx/poses',
                self._on_pose, 100,
            ))
            self._input_subscriptions.append(self.create_subscription(
                Odometry, f'/{robot}/odom',
                lambda msg, r=robot: self._on_odom(r, msg), 100,
            ))
        self.create_timer(float(self.get_parameter('sample_period').value), self._sample)

    def _load_mask(self):
        map_id = str(self.get_parameter('map_id').value)
        try:
            path = (
                Path(get_package_share_directory('multi_robot')) /
                'worlds' / map_id / 'model.sdf'
            )
            return build_world_mask(
                path,
                [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0),
                 (0.0, 1.0), (1.0, 1.0), (1.0, 2.0)],
                float(self.get_parameter('ground_truth_resolution').value),
                float(self.get_parameter('robot_inflation_radius').value),
            )
        except (OSError, ValueError, RuntimeError) as exc:
            self.get_logger().warning(f'Using dynamic-grid coverage proxy: {exc}')
            return None

    def _on_map(self, robot: str, msg: OccupancyGrid) -> None:
        total = len(msg.data)
        known = sum(1 for value in msg.data if value >= 0)
        self._dynamic_coverages[robot] = coverage_ratio(known, total)
        self._map_bytes += total
        if self._mask is None:
            return
        origin = msg.info.origin
        yaw = 2.0 * math.atan2(origin.orientation.z, origin.orientation.w)
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        resolution = float(msg.info.resolution)
        width = int(msg.info.width)
        for index, value in enumerate(msg.data):
            if value < 0 or value >= 50:
                continue
            ix = index % width
            iy = index // width
            local_x = (ix + 0.5) * resolution
            local_y = (iy + 0.5) * resolution
            x = origin.position.x + cos_yaw * local_x - sin_yaw * local_y
            y = origin.position.y + sin_yaw * local_x + cos_yaw * local_y
            mask_index = self._mask.index(x, y)
            if mask_index is not None and mask_index in self._mask.reachable:
                self._explored_free.add(mask_index)

    def _on_odom(self, robot: str, msg: Odometry) -> None:
        current = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        previous = self._last_pose.get(robot)
        if previous is not None:
            self._distance[robot] += math.hypot(
                current[0] - previous[0], current[1] - previous[1]
            )
        self._last_pose[robot] = current

    def _on_block(self, robot: str, msg: DAGBlock, recovery: bool) -> None:
        self._dag_bytes[robot] += int(msg.payload_bytes)
        if recovery:
            self._recovery_bytes[robot] += int(msg.payload_bytes)

    def _on_pose(self, msg: RobotPose) -> None:
        self._pose_bytes += len(serialize_message(msg))

    def _sample(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0.0:
            return
        if self._start is None:
            self._start = now
        duration = max(now - self._start, 1e-9)
        total_dag = sum(self._dag_bytes.values())
        if self._mask is not None:
            reachable = len(self._mask.reachable)
            explored = len(self._explored_free)
            explored_ratio = coverage_ratio(explored, reachable)
            coverage_mode = 'fixed_world_mask'
        else:
            reachable = 0
            explored = 0
            explored_ratio = (
                sum(self._dynamic_coverages.values()) / len(self._dynamic_coverages)
                if self._dynamic_coverages else 0.0
            )
            coverage_mode = 'dynamic_grid_proxy'
        team_distance = sum(self._distance.values())
        msg = Float32()
        msg.data = float(explored_ratio)
        self._coverage_pub.publish(msg)
        self._writer.write({
            'run_id': self._run_id,
            'sim_time': now,
            'explored_area_ratio': explored_ratio,
            'unknown_area_ratio': max(0.0, 1.0 - explored_ratio),
            'coverage_mode': coverage_mode,
            'robot_count': len(self._dynamic_coverages),
            'explored_free_cells': explored,
            'reachable_free_cells': reachable,
            'team_distance': team_distance,
            'coverage_efficiency': explored / max(team_distance, 1e-9),
            'total_dag_bytes': total_dag,
            'total_recovery_bytes': sum(self._recovery_bytes.values()),
            'total_pose_bytes': self._pose_bytes,
            'total_map_bytes': self._map_bytes,
            'bandwidth_bytes_per_second': (total_dag + self._pose_bytes) / duration,
        })

    def destroy_node(self):
        self._writer.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CoverageBandwidthNode()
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
