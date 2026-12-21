"""ROS 2/2D adaptation of Bayer--Faigl CRESR^p using pose-only sharing."""

import math

from fl_dag.core.cresr import choose_cresr
from fl_dag_msgs.msg import RobotPose
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose_stamped
from tf2_ros import TransformException

from .common import RELIABLE_QOS
from .frontier_selector_node import FrontierSelectorNode


class CRESRSelectorNode(FrontierSelectorNode):
    def __init__(self) -> None:
        super().__init__()
        self.declare_parameter('cross_rank_radius_m', 0.5)
        self.declare_parameter('pose_period_s', 0.2)
        self.declare_parameter('pose_history_spacing_m', 0.1)
        self._peer_paths = {}
        self._last_ranks = (0, 0.0)
        self._pose_pub = self.create_publisher(
            RobotPose, 'fl_dag/tx/poses', RELIABLE_QOS
        )
        self.create_subscription(
            RobotPose, 'fl_dag/rx/poses', self._on_peer_pose, RELIABLE_QOS
        )
        self.create_timer(float(self.get_parameter('pose_period_s').value),
                          self._broadcast_pose)

    def _broadcast_pose(self) -> None:
        position = self._robot_pose()
        if position is None:
            return
        msg = RobotPose()
        msg.robot_id = self._robot_id
        msg.pose.header.frame_id = str(self.get_parameter('map_frame').value)
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = position
        msg.pose.pose.orientation.w = 1.0
        self._pose_pub.publish(msg)

    def _on_peer_pose(self, msg: RobotPose) -> None:
        if msg.robot_id == self._robot_id:
            return
        map_frame = str(self.get_parameter('map_frame').value)
        point: PoseStamped = msg.pose
        if point.header.frame_id != map_frame:
            try:
                transform = self._tf_buffer.lookup_transform(
                    map_frame, point.header.frame_id, Time()
                )
                point = do_transform_pose_stamped(point, transform)
            except TransformException as exc:
                self.get_logger().debug(f'Waiting for peer pose TF: {exc}')
                return
        position = (float(point.pose.position.x), float(point.pose.position.y))
        history = self._peer_paths.setdefault(msg.robot_id, [])
        spacing = max(0.0, float(self.get_parameter('pose_history_spacing_m').value))
        if not history or math.dist(history[-1], position) >= spacing:
            history.append(position)

    def _choose_candidate(self, candidates, robot_pose):
        waypoints = {
            item[1]: (
                float(item[2].pose.pose.position.x),
                float(item[2].pose.pose.position.y),
            ) for item in candidates
        }
        selected = choose_cresr(
            waypoints, robot_pose, self._peer_paths,
            float(self.get_parameter('cross_rank_radius_m').value),
        )
        assert selected is not None
        waypoint_id, cross, spread = selected
        self._last_ranks = cross, spread
        return next(item for item in candidates if item[1] == waypoint_id)

    def _selection_detail(self, adjusted: bool) -> str:
        cross, spread = self._last_ranks
        return (
            f'cresr_p_adapted;cross_rank={cross};spread_rank={spread:.6f};'
            f'min_goal_distance_adjusted={str(adjusted).lower()}'
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CRESRSelectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
