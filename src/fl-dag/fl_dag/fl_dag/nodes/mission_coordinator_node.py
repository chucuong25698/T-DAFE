import json
import math

from action_msgs.msg import GoalStatus
from fl_dag_msgs.msg import RobotMissionState
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from .common import STATE_QOS


class MissionCoordinatorNode(Node):
    """Coordinate team completion and return the local robot to its initial pose."""

    def __init__(self) -> None:
        super().__init__('mission_coordinator')
        self.declare_parameter('run_id', 'debug_run')
        self.declare_parameter('robot_id', 'tb1')
        self.declare_parameter('robots', 'tb1,tb2,tb3')
        self.declare_parameter('map_frame', 'tb1/map')
        self.declare_parameter('base_frame', 'tb1/base_footprint')
        self.declare_parameter('mission_state_topic', '/fl_dag/mission_states')
        self.declare_parameter('run_state_topic', '/evaluation/run_state')
        self.declare_parameter('return_delay_s', 1.0)
        self.declare_parameter('return_retry_delay_s', 2.0)
        self.declare_parameter('return_max_retries', 3)
        self.declare_parameter('return_tolerance_m', 0.30)

        self._run_id = str(self.get_parameter('run_id').value)
        self._robot_id = str(self.get_parameter('robot_id').value)
        self._initial_pose = None
        self._state = RobotMissionState.INITIALIZING
        self._detail = 'waiting_for_initial_pose'
        self._peer_states = {}
        self._return_requested_at = None
        self._next_return_attempt_at = 0.0
        self._return_attempt = 0
        self._goal_pending = False
        self._goal_handle = None

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._state_pub = self.create_publisher(
            RobotMissionState,
            str(self.get_parameter('mission_state_topic').value),
            STATE_QOS,
        )
        self._explore_resume_pub = self.create_publisher(Bool, 'explore/resume', 10)
        self.create_subscription(
            RobotMissionState,
            str(self.get_parameter('mission_state_topic').value),
            self._on_peer_state,
            STATE_QOS,
        )
        self.create_subscription(
            String, str(self.get_parameter('run_state_topic').value),
            self._on_run_state, STATE_QOS,
        )
        self.create_timer(0.25, self._tick)
        self.create_timer(1.0, self._publish_state)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _capture_initial_pose(self) -> bool:
        if self._initial_pose is not None:
            return True
        try:
            transform = self._tf_buffer.lookup_transform(
                str(self.get_parameter('map_frame').value),
                str(self.get_parameter('base_frame').value),
                Time(),
            )
        except TransformException as exc:
            self.get_logger().debug(f'Waiting for initial pose TF: {exc}')
            return False

        pose = NavigateToPose.Goal().pose
        pose.header.frame_id = str(self.get_parameter('map_frame').value)
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = transform.transform.translation.x
        pose.pose.position.y = transform.transform.translation.y
        pose.pose.position.z = transform.transform.translation.z
        pose.pose.orientation = transform.transform.rotation
        self._initial_pose = pose
        if self._return_requested_at is None:
            self._state = RobotMissionState.EXPLORING
            self._detail = 'initial_pose_captured'
        self.get_logger().info(
            f'Initial pose captured at ({pose.pose.position.x:.3f}, '
            f'{pose.pose.position.y:.3f}) in {pose.header.frame_id}'
        )
        self._publish_state()
        return True

    def _distance_to_start(self) -> float:
        if self._initial_pose is None:
            return -1.0
        try:
            transform = self._tf_buffer.lookup_transform(
                str(self.get_parameter('map_frame').value),
                str(self.get_parameter('base_frame').value),
                Time(),
            )
        except TransformException:
            return -1.0
        return math.hypot(
            transform.transform.translation.x - self._initial_pose.pose.position.x,
            transform.transform.translation.y - self._initial_pose.pose.position.y,
        )

    def _on_peer_state(self, msg: RobotMissionState) -> None:
        if msg.run_id != self._run_id:
            return
        self._peer_states[msg.robot_id] = int(msg.state)

    def _on_run_state(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if payload.get('run_id') not in {None, '', self._run_id}:
            return
        if payload.get('state') in {'EXPLORATION_COMPLETE', 'FINISHED'}:
            self._request_return(str(payload.get('stop_reason', 'team_complete')))

    def _request_return(self, reason: str) -> None:
        if self._return_requested_at is not None:
            return
        self._return_requested_at = self._now()
        self._state = RobotMissionState.EXPLORATION_COMPLETE
        self._detail = reason
        stop = Bool()
        stop.data = False
        self._explore_resume_pub.publish(stop)
        self._publish_state()
        self.get_logger().info(
            'Team exploration complete; completion signal broadcast and return requested'
        )

    def _tick(self) -> None:
        now = self._now()
        if now <= 0.0:
            return
        if not self._capture_initial_pose():
            return
        if self._return_requested_at is None:
            return
        if self._state in {RobotMissionState.RETURNED, RobotMissionState.RETURN_FAILED}:
            return
        if self._goal_pending or self._goal_handle is not None:
            return
        delay = float(self.get_parameter('return_delay_s').value)
        if now < self._return_requested_at + max(0.0, delay):
            return
        if now < self._next_return_attempt_at:
            return
        distance = self._distance_to_start()
        tolerance = float(self.get_parameter('return_tolerance_m').value)
        if distance >= 0.0 and distance <= tolerance:
            self._state = RobotMissionState.RETURNED
            self._detail = 'already_at_initial_pose'
            self._publish_state()
            return
        if not self._client.server_is_ready():
            self._state = RobotMissionState.RETURNING
            self._detail = 'waiting_for_nav2'
            return
        self._send_return_goal()

    def _send_return_goal(self) -> None:
        self._return_attempt += 1
        self._goal_pending = True
        self._state = RobotMissionState.RETURNING
        self._detail = 'return_goal_sent'
        goal = NavigateToPose.Goal()
        goal.pose = self._initial_pose
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        future = self._client.send_goal_async(goal)
        future.add_done_callback(self._goal_response)
        self._publish_state()

    def _goal_response(self, future) -> None:
        self._goal_pending = False
        try:
            goal_handle = future.result()
        except Exception as exc:
            self._retry_or_fail(f'return_goal_error={exc}')
            return
        if goal_handle is None or not goal_handle.accepted:
            self._retry_or_fail('return_goal_rejected')
            return
        self._goal_handle = goal_handle
        result = goal_handle.get_result_async()
        result.add_done_callback(self._goal_result)

    def _goal_result(self, future) -> None:
        self._goal_handle = None
        try:
            status = future.result().status
        except Exception as exc:
            self._retry_or_fail(f'return_result_error={exc}')
            return
        distance = self._distance_to_start()
        tolerance = float(self.get_parameter('return_tolerance_m').value)
        if status == GoalStatus.STATUS_SUCCEEDED or (
            distance >= 0.0 and distance <= tolerance
        ):
            self._state = RobotMissionState.RETURNED
            self._detail = f'nav_status={status}'
            self._publish_state()
            self.get_logger().info(
                f'Returned to initial pose; distance_to_start={distance:.3f} m'
            )
            return
        self._retry_or_fail(f'nav_status={status}')

    def _retry_or_fail(self, detail: str) -> None:
        max_retries = max(1, int(self.get_parameter('return_max_retries').value))
        if self._return_attempt >= max_retries:
            self._state = RobotMissionState.RETURN_FAILED
            self._detail = detail
            self._publish_state()
            self.get_logger().error(
                f'Could not return to initial pose after {self._return_attempt} attempts: {detail}'
            )
            return
        self._state = RobotMissionState.RETURNING
        self._detail = f'{detail};retry_scheduled'
        retry_delay = float(self.get_parameter('return_retry_delay_s').value)
        self._next_return_attempt_at = self._now() + max(0.0, retry_delay)
        self._publish_state()

    def _publish_state(self) -> None:
        msg = RobotMissionState()
        msg.run_id = self._run_id
        msg.robot_id = self._robot_id
        msg.timestamp = self.get_clock().now().to_msg()
        msg.state = int(self._state)
        if self._initial_pose is not None:
            msg.initial_pose = self._initial_pose
        msg.distance_to_start = self._distance_to_start()
        msg.return_attempt = int(self._return_attempt)
        msg.detail = self._detail
        self._state_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionCoordinatorNode()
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
