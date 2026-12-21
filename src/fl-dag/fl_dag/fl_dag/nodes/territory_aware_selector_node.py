import copy
import json
import math

from action_msgs.msg import GoalStatus
from fl_dag.core import (
    CompletionPoint, GrowthVector, TerritoryRegion, is_disk_fully_known,
    score_frontier,
)
from fl_dag_msgs.msg import (
    CausalTrace, DecisionTrace, FrontierEntity, FrontierStateSnapshot, GrowthDirection,
    SelectorDecision, TerritorySummary,
)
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


class TerritoryAwareSelectorNode(Node):
    def __init__(self) -> None:
        super().__init__('territory_aware_selector')
        self.declare_parameter('robot_id', 'tb1')
        self.declare_parameter('run_id', '')
        self.declare_parameter('attempt_id', 'attempt_001')
        self.declare_parameter('robots', 'tb1,tb2,tb3')
        self.declare_parameter('state_topic', 'fl_dag/frontier_states')
        self.declare_parameter('map_topic', 'map')
        self.declare_parameter('territory_topic', 't_dafe/territory')
        self.declare_parameter('growth_topic', 't_dafe/growth_direction')
        self.declare_parameter('decision_trace_topic', 't_dafe/decision_trace')
        self.declare_parameter('selector_decision_topic', 'fl_dag/selector_decisions')
        self.declare_parameter('selection_period', 2.0)
        self.declare_parameter('map_frame', 'tb1/map')
        self.declare_parameter('base_frame', 'tb1/base_footprint')
        self.declare_parameter('send_nav2_goal', True)
        self.declare_parameter('require_team_ready', False)
        self.declare_parameter('team_ready_topic', '/fl_dag/team_ready')
        self.declare_parameter('failure_cooldown_s', 300.0)
        self.declare_parameter('local_goal_frames_only', True)
        self.declare_parameter('allow_remote_frontier_fallback', True)
        self.declare_parameter('free_space_filter_enabled', True)
        self.declare_parameter('free_space_radius_cells', 10)
        self.declare_parameter('min_goal_distance_m', 0.50)
        self.declare_parameter('heading_sigma', 3.0)
        self.declare_parameter('w_distance', 1.0)
        self.declare_parameter('w_information_gain', 1.0)
        self.declare_parameter('w_lifecycle', 1.0)
        self.declare_parameter('w_assignment', 2.0)
        self.declare_parameter('w_missing', 1.0)
        self.declare_parameter('w_stale', 1.0)
        self.declare_parameter('w_failure', 1.0)
        self.declare_parameter('w_region', 1.0)
        self.declare_parameter('w_heading', 0.5)

        self._robot_id = str(self.get_parameter('robot_id').value)
        self._frontiers = {}
        self._territories = {}
        self._growth = {}
        self._current_frontier = ''
        self._current_goal = None
        self._last_cancelled_frontier = ''
        self._failed_until = {}
        self._mission_active = True
        self._allocator_started = False
        self._team_ready = not bool(self.get_parameter('require_team_ready').value)
        self._map = None
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._trace_pub = self.create_publisher(
            DecisionTrace,
            str(self.get_parameter('decision_trace_topic').value),
            RELIABLE_QOS,
        )
        self._decision_pub = self.create_publisher(
            SelectorDecision,
            str(self.get_parameter('selector_decision_topic').value),
            RELIABLE_QOS,
        )
        self._causal = self.create_publisher(CausalTrace, 'fl_dag/causal_trace', RELIABLE_QOS)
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
            TerritorySummary,
            str(self.get_parameter('territory_topic').value),
            self._on_territory,
            RELIABLE_QOS,
        )
        self.create_subscription(
            GrowthDirection,
            str(self.get_parameter('growth_topic').value),
            self._on_growth,
            RELIABLE_QOS,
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
            self._cancel_goal(current, reason='team_exploration_complete')
        if current is not None:
            self._publish_selector_decision(
                SelectorDecision.RELEASED, current, detail='team_exploration_complete'
            )
        self._current_frontier = ''
        self._current_goal = None

    def _on_snapshot(self, msg: FrontierStateSnapshot) -> None:
        self._frontiers = {frontier.frontier_id: frontier for frontier in msg.frontiers}
        current = self._frontiers.get(self._current_frontier)
        if current is not None and (current.is_terminal or current.is_stale):
            publish_causal(
                self, self._causal, 'SNAPSHOT_RECEIVED',
                block_id=current.last_block_id, event_id=current.last_event_id,
                frontier_id=current.frontier_id,
                detail=f'terminal={current.is_terminal};stale={current.is_stale}',
            )
            if self._current_goal is not None:
                self._cancel_goal(current, reason='terminal_or_stale_after_replay')
            self._publish_selector_decision(
                SelectorDecision.CANCELLED_STALE,
                current,
                current.last_event_id,
                current.last_block_id,
                'terminal_or_stale_after_replay',
            )
            self._publish_cancel_trace(current)
            self._current_frontier = ''
            self._current_goal = None

    def _on_territory(self, msg: TerritorySummary) -> None:
        region = TerritoryRegion(
            robot_id=msg.robot_id,
            region_sigma=float(msg.region_sigma),
            dbscan_epsilon_r=float(msg.dbscan_epsilon_r),
            dbscan_min_pts=int(msg.dbscan_min_pts),
            cluster_count=int(msg.cluster_count),
            dbscan_noise_count=int(msg.dbscan_noise_count),
        )
        centers = []
        for index, point in enumerate(msg.influence_centers):
            frontier_id = (
                msg.completed_frontier_ids[index]
                if index < len(msg.completed_frontier_ids)
                else f'{msg.robot_id}:center:{index}'
            )
            centers.append(CompletionPoint(
                frontier_id=frontier_id,
                x=float(point.x),
                y=float(point.y),
                order=index,
            ))
        region.centers = centers
        self._territories[msg.robot_id] = region

    def _on_growth(self, msg: GrowthDirection) -> None:
        self._growth[msg.robot_id] = GrowthVector(
            robot_id=msg.robot_id,
            origin=(float(msg.origin.x), float(msg.origin.y)),
            direction=(float(msg.direction.x), float(msg.direction.y)),
            confidence=float(msg.confidence),
            last_frontier_id=msg.last_completed_frontier_id,
            supporting_frontier_ids=list(msg.supporting_frontier_ids),
        )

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

    def _weights(self):
        return {
            'distance': float(self.get_parameter('w_distance').value),
            'information_gain': float(self.get_parameter('w_information_gain').value),
            'lifecycle': float(self.get_parameter('w_lifecycle').value),
            'assignment': float(self.get_parameter('w_assignment').value),
            'missing': float(self.get_parameter('w_missing').value),
            'stale': float(self.get_parameter('w_stale').value),
            'failure': float(self.get_parameter('w_failure').value),
            'region': float(self.get_parameter('w_region').value),
            'heading': float(self.get_parameter('w_heading').value),
        }

    def _eligible(self, frontier: FrontierEntity) -> bool:
        if frontier.is_terminal or frontier.is_stale:
            return False
        if self._is_in_failure_cooldown(frontier.frontier_id):
            return False
        if int(frontier.current_state) in {
            FrontierEntity.OBSERVED, FrontierEntity.CANDIDATE,
            FrontierEntity.RELEASED,
        }:
            return True
        if frontier.selected_by == self._robot_id:
            return True
        return False

    def _select(self) -> None:
        if (
            not self._mission_active or not self._team_ready or
            self._current_frontier
        ):
            return
        if (
            bool(self.get_parameter('free_space_filter_enabled').value) and
            self._map is None
        ):
            return
        eligible = [
            item for item in self._frontiers.values() if self._eligible(item)
        ]
        candidates = [
            frontier for frontier in (
                self._localize_frontier(item) for item in eligible
            )
            if frontier is not None and not self._is_fully_known(frontier)
        ]
        remote_fallback = False
        if (
            not candidates and
            bool(self.get_parameter('allow_remote_frontier_fallback').value)
        ):
            candidates = [
                frontier for frontier in (
                    self._localize_frontier(item, allow_foreign=True)
                    for item in eligible
                )
                if frontier is not None and not self._is_fully_known(frontier)
            ]
            remote_fallback = bool(candidates)
        if not candidates:
            return
        robot_pose = self._robot_pose()
        if robot_pose is None:
            return
        costs = [
            score_frontier(
                self._robot_id,
                frontier,
                robot_pose,
                self._territories,
                self._growth,
                self._weights(),
                float(self.get_parameter('heading_sigma').value),
            )
            for frontier in candidates
        ]
        best = min(costs, key=lambda item: (item.score, item.frontier_id))
        if self._current_frontier == best.frontier_id:
            return
        frontier = next(item for item in candidates if item.frontier_id == best.frontier_id)
        frontier, adjusted = self._ensure_min_goal_distance(frontier, robot_pose)
        goal_sent = self._maybe_send_goal(frontier)
        if not goal_sent:
            return
        self._current_frontier = frontier.frontier_id
        for candidate, cost in zip(candidates, costs):
            trace_frontier = frontier if cost.frontier_id == best.frontier_id else candidate
            self._publish_trace(
                trace_frontier,
                cost,
                cost.frontier_id == best.frontier_id,
                len(candidates),
                goal_sent=cost.frontier_id == best.frontier_id,
            )
        detail = 'territory_aware_selected'
        if adjusted:
            detail = 'territory_aware_selected_min_goal_distance'
        if remote_fallback:
            detail = f'{detail}_remote_fallback'
        self._publish_selector_decision(SelectorDecision.SELECTED, frontier, detail=detail)

    def _maybe_send_goal(self, frontier: FrontierEntity) -> bool:
        if not bool(self.get_parameter('send_nav2_goal').value):
            return False
        if not self._client.server_is_ready():
            return False
        goal = NavigateToPose.Goal()
        goal.pose = frontier.pose
        if not goal.pose.header.frame_id:
            goal.pose.header.frame_id = str(self.get_parameter('map_frame').value)
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        try:
            future = self._client.send_goal_async(goal)
        except Exception as exc:
            self.get_logger().warning(f'Could not send Nav2 goal: {exc}')
            return False
        future.add_done_callback(lambda result, f=frontier: self._goal_response(result, f))
        publish_causal(
            self, self._causal, 'GOAL_SENT', frontier_id=frontier.frontier_id,
            detail=f'after_cancel_frontier={self._last_cancelled_frontier}',
        )
        return True

    @staticmethod
    def _goal_uuid(goal_handle) -> str:
        return bytes(goal_handle.goal_id.uuid).hex()

    def _cancel_goal(self, frontier: FrontierEntity | None, *, reason: str) -> None:
        goal_handle = self._current_goal
        if goal_handle is None:
            return
        goal_uuid = self._goal_uuid(goal_handle)
        frontier_id = frontier.frontier_id if frontier is not None else self._current_frontier
        block_id = frontier.last_block_id if frontier is not None else ''
        event_id = frontier.last_event_id if frontier is not None else ''
        publish_causal(
            self, self._causal, 'CANCEL_REQUESTED',
            block_id=block_id, event_id=event_id,
            frontier_id=frontier_id, goal_uuid=goal_uuid, detail=reason,
        )
        self._last_cancelled_frontier = frontier_id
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
            block_id=block_id, event_id=event_id,
            frontier_id=frontier_id, goal_uuid=goal_uuid,
            nav_status='canceling' if acknowledged else 'unconfirmed',
            detail=detail,
        )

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
            growth = self._growth.get(self._robot_id)
            if growth is not None:
                dx, dy = growth.direction
                distance = math.hypot(dx, dy)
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
                self._cancel_goal(frontier, reason='team_exploration_complete')
            return
        if goal_handle is None or not goal_handle.accepted:
            publish_causal(
                self, self._causal, 'GOAL_REJECTED', frontier_id=frontier.frontier_id,
            )
            self._publish_selector_decision(
                SelectorDecision.FAILED, frontier, detail='goal_rejected'
            )
            self._mark_failed_frontier(frontier.frontier_id)
            self._current_frontier = ''
            return
        self._current_goal = goal_handle
        goal_uuid = self._goal_uuid(goal_handle)
        publish_causal(
            self, self._causal, 'GOAL_ACCEPTED',
            frontier_id=frontier.frontier_id, goal_uuid=goal_uuid,
        )
        self._publish_selector_decision(SelectorDecision.STARTED, frontier)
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
            self, self._causal, 'GOAL_RESULT',
            frontier_id=frontier.frontier_id, goal_uuid=goal_uuid,
            nav_status=str(status),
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
        self._publish_selector_decision(decision, frontier, detail=f'nav_status={status}')
        self._current_frontier = ''
        self._current_goal = None

    def _publish_selector_decision(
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

    def _publish_cancel_trace(self, frontier: FrontierEntity) -> None:
        trace = DecisionTrace()
        trace.robot_id = self._robot_id
        trace.timestamp = self.get_clock().now().to_msg()
        trace.decision_type = DecisionTrace.CANCELLED_STALE
        trace.frontier_id = frontier.frontier_id
        trace.canonical_frontier_id = frontier.frontier_id
        trace.goal_pose = frontier.pose
        trace.reason = 'terminal_or_stale_after_replay'
        trace.cause_event_id = frontier.last_event_id
        trace.cause_block_id = frontier.last_block_id
        self._trace_pub.publish(trace)

    def _publish_trace(
        self,
        frontier: FrontierEntity,
        cost,
        selected: bool,
        candidate_count: int,
        goal_sent: bool = False,
    ) -> None:
        trace = DecisionTrace()
        trace.robot_id = self._robot_id
        trace.timestamp = self.get_clock().now().to_msg()
        trace.decision_type = DecisionTrace.SELECTED if selected else DecisionTrace.EVALUATED
        trace.selected = bool(selected)
        trace.goal_sent = bool(selected and goal_sent)
        trace.frontier_id = frontier.frontier_id
        trace.canonical_frontier_id = frontier.frontier_id
        trace.goal_pose = frontier.pose
        trace.score = float(cost.score)
        trace.info_gain = float(cost.info_gain)
        trace.travel_cost = float(cost.travel_cost)
        trace.lifecycle_risk = float(cost.lifecycle_risk)
        trace.duplicate_penalty = float(cost.duplicate_penalty)
        trace.missing_uncertainty_penalty = float(cost.missing_uncertainty_penalty)
        trace.stale_penalty = float(cost.stale_penalty)
        trace.failure_history_penalty = float(cost.failure_history_penalty)
        trace.region_penalty = float(cost.region_penalty)
        trace.heading_penalty = float(cost.heading_penalty)
        trace.path_overlap_penalty = float(cost.path_overlap_penalty)
        trace.path_overlap_available = bool(cost.path_overlap_available)
        trace.path_overlap_ratio = float(cost.path_overlap_ratio)
        trace.assignment_solver = 'local_greedy'
        trace.candidate_count = int(candidate_count)
        trace.robot_count = len([
            item for item in str(
                self.get_parameter('robots').value
            ).split(',') if item
        ])
        trace.reason = 'selected_min_cost' if selected else 'candidate_evaluated'
        self._trace_pub.publish(trace)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TerritoryAwareSelectorNode()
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
