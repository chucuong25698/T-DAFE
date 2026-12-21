import math

from fl_dag_msgs.msg import FrontierStateSnapshot
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import robot_list, run_directory, stamp_to_float
from .csv_writer import CsvWriter


class FrontierMatcherNode(Node):
    def __init__(self) -> None:
        super().__init__('frontier_matcher')
        self.declare_parameter('run_id', 'debug_run')
        self.declare_parameter('output_dir', 'results')
        self.declare_parameter('robots', 'tb1,tb2,tb3')
        self.declare_parameter('match_radius', 0.5)
        self._run_id = str(self.get_parameter('run_id').value)
        self._radius = float(self.get_parameter('match_radius').value)
        self._canonical = {}
        directory = run_directory(self.get_parameter('output_dir').value, self._run_id)
        self._writer = CsvWriter(directory / 'frontier_matching.csv', [
            'run_id', 'sim_time', 'canonical_id', 'robot_id', 'local_frontier_id',
            'pose_x', 'pose_y', 'pose_frame_id', 'match_distance',
            'match_confidence', 'ambiguous',
        ])
        self._input_subscriptions = [
            self.create_subscription(
                FrontierStateSnapshot, f'/{robot}/fl_dag/frontier_states',
                self._on_snapshot, 100,
            ) for robot in robot_list(self.get_parameter('robots').value)
        ]

    def _on_snapshot(self, msg: FrontierStateSnapshot) -> None:
        sim_time = stamp_to_float(msg.timestamp)
        for frontier in msg.frontiers:
            x = frontier.pose.pose.position.x
            y = frontier.pose.pose.position.y
            frame = frontier.pose.header.frame_id
            candidates = sorted(
                (
                    (math.hypot(x - value[0], y - value[1]), key)
                    for key, value in self._canonical.items()
                    if value[2] == frame
                ),
                key=lambda item: (item[0], item[1]),
            )
            within = [item for item in candidates if item[0] <= self._radius]
            ambiguous = len(within) > 1 and abs(within[0][0] - within[1][0]) < 1e-6
            if within and not ambiguous:
                distance, canonical_id = within[0]
            else:
                canonical_id = f'{frame}:{round(x / self._radius)}:{round(y / self._radius)}'
                distance = 0.0
                self._canonical.setdefault(canonical_id, (x, y, frame))
            confidence = max(0.0, 1.0 - distance / self._radius) if self._radius else 1.0
            self._writer.write({
                'run_id': self._run_id,
                'sim_time': sim_time,
                'canonical_id': canonical_id,
                'robot_id': msg.robot_id,
                'local_frontier_id': frontier.frontier_id,
                'pose_x': x,
                'pose_y': y,
                'pose_frame_id': frame,
                'match_distance': distance,
                'match_confidence': confidence,
                'ambiguous': int(ambiguous),
            })

    def destroy_node(self):
        self._writer.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FrontierMatcherNode()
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
