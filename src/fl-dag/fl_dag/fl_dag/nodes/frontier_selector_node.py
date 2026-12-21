import copy
import json
import math

from action_msgs.msg import GoalStatus
from fl_dag.core import is_disk_fully_known
from fl_dag_msgs.msg import CausalTrace, FrontierEntity, FrontierStateSnapshot, SelectorDecision
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_geometry_msgs import do_transform_pose_stamped
from tf2_ros import Buffer, TransformException, TransformListener

from .common import MAP_QOS, RELIABLE_QOS, STATE_QOS, publish_causal


class FrontierSelectorNode(Node):
    def __init__(self) -> None:
        super().__init__('frontier_selector')
        self.declare_parameter('robot_id', 'tb1')
        self.declare_parameter('run_id', '')
        self.declare_parameter('attempt_id', 'attempt_001')
        self.declare_parameter('state_topic', 'fl_dag/frontier_states')
        self.declare_parameter('map_topic', 'map')
        self.declare_parameter('decision_topic', 'fl_dag/selector_decisions')
        self.declare_parameter('selection_period', 1.0)
        self.declare_parameter('map_frame', 'tb1/map')
        self.declare_parameter('base_frame', 'tb1/base_footprint')
        self.declare_parameter('distance_weight', 1.0)
        self.declare_parameter('gain_weight', 0.2)
        self.declare_parameter('failure_cooldown_s', 300.0)
        self.declare_parameter('local_goal_frames_only', True)
        self.declare_parameter('allow_remote_frontier_fallback', True)
        self.declare_parameter('free_space_filter_enabled', True)
        self.declare_parameter('free_space_radius_cells', 10)
        self.declare_parameter('min_goal_distance_m', 0.50)
        self.declare_parameter('require_team_ready', False)
        self.declare_parameter('team_ready_topic', '/fl_dag/team_ready')

        self._robot_id = str(self.get_parameter('robot_id').value)
        self._frontiers = {}
        self._current_frontier = ''
        self._current_goal = None
        self._failed_until = {}
        self._mission_active = True
        self._allocator_started = False
        self._team_ready = not bool(self.get_parameter('require_team_ready').value)
        self._map = None
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._decision_pub = self.create_publisher(
            SelectorDecision,
            str(self.get_parameter('decision_topic').value),
            RELIABLE_QOS,
        )
        self._causal = self.create_publisher(
            CausalTrace, 'fl_dag/causal_trace', RELIABLE_QOS
        )
        self._allocator_started_pub = self.create_publisher(
            SelectorDecision, '/fl_dag/allocator_started', STATE_QOS
        )
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_subscription(
            FrontierStateSnapshot,
            str(self.get_parameter('state_topic').value),
            self._on_snapshot,
            STATE_QOS,
        )
        self.create_subscription(
            OccupancyGrid,
            str(self.get_parameter('map_topic').value),
            self._on_map,
            MAP_QOS,
        )
        self.create_subscription(
            String, '/evaluation/run_state', self._on_run_state, STATE_QOS
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter('team_ready_topic').value),
            self._on_team_ready,
            STATE_QOS,
        )
        self.create_timer(float(self.get_parameter('selection_period').value), self._select)

    def _on_team_ready(self, msg: Bool) -> None:
        self._team_ready = bool(msg.data)

    def _on_map(self, msg: OccupancyGrid) -> None:
        self._map = msg

    def _is_fully_known(self, frontier: FrontierEntity) -> bool:
        if not bool(self.get_parameter('free_space_filter_enabled').value):
            return False
        return is_disk_fully_known(
            self._map,
            frontier.pose.pose.position.x,
            frontier.pose.pose.position.y,
            frontier.pose.header.frame_id,
            int(self.get_parameter('free_space_radius_cells').value),
        )

    def _on_run_state(self, msg: String) -> None:
        try:
            state = json.loads(msg.data).get('state')
        except json.JSONDecodeError:
            return
        if state not in {'EXPLORATION_COMPLETE', 'FINISHED'} or not self._mission_active:
            return
        self._mission_active = False
        current = self._frontiers.get(self._current_frontier)
        if self._current_goal is not None:
            self._cancel_goal(current, 'team_exploration_complete')
        if current is not None:
            self._publish_decision(
                SelectorDecision.RELEASED, current, detail='team_exploration_complete'
            )
        self._current_frontier = ''
        self._current_goal = None

    def _on_snapshot(self, msg: FrontierStateSnapshot) -> None:
        self._frontiers = {frontier.frontier_id: frontier for frontier in msg.frontiers}
        current = self._frontiers.get(self._current_frontier)
        if current is not None and current.is_terminal:
            cause_event = current.last_event_id
            cause_block = current.last_block_id
            if self._current_goal is not None:
                self._cancel_goal(current, 'terminal_state_after_sync')
            self._publish_decision(
                SelectorDecision.CANCELLED_STALE, current,
                cause_event, cause_block, 'terminal_state_after_sync',
            )
            self._current_frontier = ''
            self._current_goal = None

    def _robot_pose(self):
        try:
            transform = self._tf_buffer.lookup_transform(
                str(self.get_parameter('map_frame').value),
                str(self.get_parameter('base_frame').value),
                Time(),
            )
            return transform.transform.translation.x, transform.transform.translation.y
        except TransformException as exc:
            self.get_logger().debug(f'Waiting for robot pose TF: {exc}')
            return None

    def _select(self) -> None:
        if (
            not self._mission_active or not self._team_ready or
            self._current_frontier or
            not self._client.server_is_ready()
        ):
            return
        if (
            bool(self.get_parameter('free_space_filter_enabled').value) and
            self._map is None
        ):
            return
        robot_pose = self._robot_pose()
        if robot_pose is None:
            return
        robot_x, robot_y = robot_pose
        eligible = []
        for frontier in self._frontiers.values():
            if frontier.is_terminal or frontier.is_stale:
                continue
            if self._is_in_failure_cooldown(frontier.frontier_id):
                continue
            if frontier.current_state not in {
                FrontierEntity.OBSERVED, FrontierEntity.CANDIDATE,
                FrontierEntity.RELEASED,
            }:
                continue
            eligible.append(frontier)
        localized = [
            frontier for frontier in (
                self._localize_frontier(item) for item in eligible
            )
            if frontier is not None and not self._is_fully_known(frontier)
        ]
        remote_fallback = False
        if (
            not localized and
            bool(self.get_parameter('allow_remote_frontier_fallback').value)
        ):
            localized = [
                frontier for frontier in (
                    self._localize_frontier(item, allow_foreign=True)
                    for item in eligible
                )
                if frontier is not None and not self._is_fully_known(frontier)
            ]
            remote_fallback = bool(localized)
        candidates = []
        for frontier in localized:
            if frontier is None:
                continue
            distance = math.hypot(
                frontier.pose.pose.position.x - robot_x,
                frontier.pose.pose.position.y - robot_y,
            )
            score = (
                float(self.get_parameter('distance_weight').value) * distance -
                float(self.get_parameter('gain_weight').value) * frontier.confidence
            )
            candidates.append((score, frontier.frontier_id, frontier))
        if not candidates:
            return
        _, _, frontier = self._choose_candidate(candidates, (robot_x, robot_y))
        frontier, adjusted = self._ensure_min_goal_distance(frontier, (robot_x, robot_y))
        goal = NavigateToPose.Goal()
        goal.pose = frontier.pose
        if not goal.pose.header.frame_id:
            goal.pose.header.frame_id = str(self.get_parameter('map_frame').value)
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        try:
            future = self._client.send_goal_async(goal)
        except Exception as exc:
            self.get_logger().warning(f'Could not send Nav2 goal: {exc}')
            return
        self._current_frontier = frontier.frontier_id
        detail = self._selection_detail(adjusted)
        if remote_fallback:
            detail = f'{detail or "basic_selected"}_remote_fallback'
        self._publish_decision(SelectorDecision.SELECTED, frontier, detail=detail)
        publish_causal(
            self, self._causal, 'GOAL_SENT', frontier_id=frontier.frontier_id,
            detail=detail,
        )
        future.add_done_callback(lambda result, f=frontier: self._goal_response(result, f))

    @staticmethod
    def _goal_uuid(goal_handle) -> str:
        return bytes(goal_handle.goal_id.uuid).hex()

    def _cancel_goal(self, frontier: FrontierEntity | None, reason: str) -> None:
        goal_handle = self._current_goal
        if goal_handle is None:
            return
        goal_uuid = self._goal_uuid(goal_handle)
        frontier_id = frontier.frontier_id if frontier is not None else self._current_frontier
        block_id = frontier.last_block_id if frontier is not None else ''
        event_id = frontier.last_event_id if frontier is not None else ''
        publish_causal(
            self, self._causal, 'CANCEL_REQUESTED',
            block_id=block_id, event_id=event_id, frontier_id=frontier_id,
            goal_uuid=goal_uuid, detail=reason,
        )
        try:
            future = goal_handle.cancel_goal_async()
            future.add_done_callback(
                lambda result, b=block_id, e=event_id, f=frontier_id, g=goal_uuid:
                self._cancel_response(result, b, e, f, g)
            )
        except Exception as exc:
            publish_causal(
                self, self._causal, 'CANCEL_ERROR', block_id=block_id,
                event_id=event_id, frontier_id=frontier_id,
                goal_uuid=goal_uuid, detail=str(exc),
            )

    def _cancel_response(self, future, block_id: str, event_id: str,
                         frontier_id: str, goal_uuid: str) -> None:
        try:
            response = future.result()
            acknowledged = any(
                bytes(item.goal_id.uuid).hex() == goal_uuid
                for item in response.goals_canceling
            )
            detail = f'goals_canceling={len(response.goals_canceling)}'
        except Exception as exc:
            acknowledged = False
            detail = f'error={exc}'
        publish_causal(
            self, self._causal,
            'CANCEL_ACKNOWLEDGED' if acknowledged else 'CANCEL_NOT_ACKNOWLEDGED',
            block_id=block_id, event_id=event_id, frontier_id=frontier_id,
            goal_uuid=goal_uuid, nav_status='canceling' if acknowledged else 'unconfirmed',
            detail=detail,
        )

    def _choose_candidate(self, candidates, robot_pose):
        return min(candidates, key=lambda item: (item[0], item[1]))

    def _selection_detail(self, adjusted: bool) -> str:
        return 'basic_selected_min_goal_distance' if adjusted else ''

    def _localize_frontier(
        self,
        frontier: FrontierEntity,
        allow_foreign: bool = False,
    ) -> FrontierEntity | None:
        map_frame = str(self.get_parameter('map_frame').value)
        output = copy.deepcopy(frontier)
        source_frame = output.pose.header.frame_id or map_frame
        output.pose.header.stamp = self.get_clock().now().to_msg()
        if (
            bool(self.get_parameter('local_goal_frames_only').value) and
            source_frame != map_frame and
            not allow_foreign
        ):
            self.get_logger().debug(
                f'Skip frontier {frontier.frontier_id}: source frame '
                f'{source_frame} is not local map frame {map_frame}'
            )
            return None
        if source_frame == map_frame:
            output.pose.header.frame_id = map_frame
            return output
        try:
            transform = self._tf_buffer.lookup_transform(map_frame, source_frame, Time())
        except TransformException as exc:
            self.get_logger().debug(
                f'Skip frontier {frontier.frontier_id}: no TF {map_frame} <- '
                f'{source_frame}: {exc}'
            )
            return None
        output.pose = do_transform_pose_stamped(output.pose, transform)
        output.pose.header.frame_id = map_frame
        output.pose.header.stamp = self.get_clock().now().to_msg()
        return output

    def _ensure_min_goal_distance(
        self,
        frontier: FrontierEntity,
        robot_pose: tuple[float, float],
    ) -> tuple[FrontierEntity, bool]:
        min_distance = float(self.get_parameter('min_goal_distance_m').value)
        if min_distance <= 0.0:
            return frontier, False
        robot_x, robot_y = robot_pose
        goal_x = float(frontier.pose.pose.position.x)
        goal_y = float(frontier.pose.pose.position.y)
        dx = goal_x - robot_x
        dy = goal_y - robot_y
        distance = math.hypot(dx, dy)
        if distance >= min_distance:
            return frontier, False
        if distance < 1e-6:
            dx, dy, distance = 1.0, 0.0, 1.0
        output = copy.deepcopy(frontier)
        output.pose.pose.position.x = robot_x + dx / distance * min_distance
        output.pose.pose.position.y = robot_y + dy / distance * min_distance
        return output, True

    def _is_in_failure_cooldown(self, frontier_id: str) -> bool:
        until = self._failed_until.get(frontier_id, 0.0)
        if until <= 0.0:
            return False
        now = self.get_clock().now().nanoseconds / 1e9
        if now >= until:
            self._failed_until.pop(frontier_id, None)
            return False
        return True

    def _mark_failed_frontier(self, frontier_id: str) -> None:
        cooldown = float(self.get_parameter('failure_cooldown_s').value)
        if cooldown <= 0.0:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        self._failed_until[frontier_id] = now + cooldown

    def _goal_response(self, future, frontier: FrontierEntity) -> None:
        goal_handle = future.result()
        if not self._mission_active:
            if goal_handle is not None and goal_handle.accepted:
                self._current_goal = goal_handle
                self._cancel_goal(frontier, 'team_exploration_complete')
            return
        if goal_handle is None or not goal_handle.accepted:
            publish_causal(
                self, self._causal, 'GOAL_REJECTED', frontier_id=frontier.frontier_id,
            )
            self._publish_decision(SelectorDecision.FAILED, frontier, detail='goal_rejected')
            self._mark_failed_frontier(frontier.frontier_id)
            self._current_frontier = ''
            return
        self._current_goal = goal_handle
        goal_uuid = self._goal_uuid(goal_handle)
        publish_causal(
            self, self._causal, 'GOAL_ACCEPTED',
            frontier_id=frontier.frontier_id, goal_uuid=goal_uuid,
        )
        self._publish_decision(SelectorDecision.STARTED, frontier)
        result = goal_handle.get_result_async()
        result.add_done_callback(
            lambda value, f=frontier, g=goal_uuid: self._goal_result(value, f, g)
        )

    def _goal_result(self, future, frontier: FrontierEntity, goal_uuid: str) -> None:
        try:
            status = future.result().status
        except Exception as exc:
            self.get_logger().warning(f'Nav2 result failed: {exc}')
            status = GoalStatus.STATUS_ABORTED
        publish_causal(
            self, self._causal, 'GOAL_RESULT', frontier_id=frontier.frontier_id,
            goal_uuid=goal_uuid, nav_status=str(status),
        )
        if (
            not self._mission_active or
            self._current_frontier != frontier.frontier_id
        ):
            return
        decision = (
            SelectorDecision.COMPLETED
            if status == GoalStatus.STATUS_SUCCEEDED
            else SelectorDecision.FAILED
        )
        if decision == SelectorDecision.FAILED:
            self._mark_failed_frontier(frontier.frontier_id)
        self._publish_decision(decision, frontier, detail=f'nav_status={status}')
        self._current_frontier = ''
        self._current_goal = None

    def _publish_decision(
        self,
        decision_type: int,
        frontier: FrontierEntity,
        cause_event_id: str = '',
        cause_block_id: str = '',
        detail: str = '',
    ) -> None:
        msg = SelectorDecision()
        msg.robot_id = self._robot_id
        msg.timestamp = self.get_clock().now().to_msg()
        msg.decision_type = int(decision_type)
        msg.frontier_id = frontier.frontier_id
        msg.goal_pose = frontier.pose
        msg.cause_event_id = cause_event_id
        msg.cause_block_id = cause_block_id
        msg.detail = detail
        self._decision_pub.publish(msg)
        if decision_type == SelectorDecision.STARTED and not self._allocator_started:
            self._allocator_started = True
            self._allocator_started_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FrontierSelectorNode()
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
