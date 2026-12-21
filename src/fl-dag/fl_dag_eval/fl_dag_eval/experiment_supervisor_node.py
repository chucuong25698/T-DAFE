import json
from pathlib import Path

from fl_dag_msgs.msg import (
    FrontierStateSnapshot, GraphSummary, RobotActivity, RobotMissionState,
    SelectorDecision,
)
from explore_lite_msgs.msg import FrontierCandidateArray
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

from .common import STATE_QOS, robot_list, run_directory, stamp_to_float


class ExperimentSupervisorNode(Node):
    def __init__(self) -> None:
        super().__init__('experiment_supervisor')
        self.declare_parameter('run_id', 'debug_run')
        self.declare_parameter('output_dir', 'results')
        self.declare_parameter('robots', 'tb1,tb2,tb3')
        self.declare_parameter('network_profile', 'N0')
        self.declare_parameter('blackout_windows', '')
        dynamic_double = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter('timeout_seconds', 900.0, dynamic_double)
        self.declare_parameter('coverage_threshold', 0.90, dynamic_double)
        self.declare_parameter('stop_on_no_frontiers', True)
        self.declare_parameter('no_frontier_hold_time', 25.0, dynamic_double)
        self.declare_parameter('startup_grace_seconds', 20.0, dynamic_double)
        self.declare_parameter('reconnect_settle_time', 45.0, dynamic_double)
        self.declare_parameter('success_requires_coverage', True)
        self.declare_parameter('allocator_start_timeout_seconds', 120.0, dynamic_double)
        self.declare_parameter('continue_on_partial_allocator_start', True)
        self.declare_parameter('startup_wait_log_period_seconds', 30.0, dynamic_double)
        self.declare_parameter('nav_state_request_timeout_seconds', 3.0, dynamic_double)
        self.declare_parameter('wait_for_return', True)
        self.declare_parameter('return_timeout_seconds', 180.0, dynamic_double)
        self.declare_parameter('fail_on_robot_stall', True)

        self._run_id = str(self.get_parameter('run_id').value)
        self._robots = robot_list(self.get_parameter('robots').value)
        self._directory = run_directory(self.get_parameter('output_dir').value, self._run_id)
        self._profile = str(self.get_parameter('network_profile').value)
        self._blackouts = self._parse_blackouts(
            str(self.get_parameter('blackout_windows').value)
        )
        self._start = None
        self._clock_started_at = None
        self._no_frontier_since = None
        self._states = {}
        self._detector_frontiers = {}
        self._nav_lifecycle_states = {}
        self._nav_state_futures = {}
        self._seen_frontier = False
        self._active_goals = set()
        self._allocator_started_robots = {}
        self._allocator_degraded = False
        self._allocator_degraded_ever = False
        self._allocator_missing_robots = []
        self._last_startup_wait_log_at = None
        self._last_startup_wait_reason = ''
        self._pending_gaps = {}
        self._coverage = 0.0
        self._coverage_received = False
        self._team_ready = False
        self._team_ready_at = None
        self._exploration_complete = False
        self._exploration_complete_at = None
        self._exploration_success = False
        self._exploration_stop_reason = ''
        self._mission_states = {}
        self._stalled_robots = set()
        self._ever_stalled_robots = set()
        self._finished = False
        self._publisher = self.create_publisher(
            String, '/evaluation/run_state', STATE_QOS
        )
        self._team_ready_pub = self.create_publisher(
            Bool, '/fl_dag/team_ready', STATE_QOS
        )
        self._nav_clients = {
            robot: ActionClient(
                self, NavigateToPose, f'/{robot}/navigate_to_pose'
            )
            for robot in self._robots
        }
        self._nav_state_clients = {
            robot: self.create_client(
                GetState, f'/{robot}/bt_navigator/get_state'
            )
            for robot in self._robots
        }
        self.create_service(Trigger, '/evaluation/stop_run', self._stop_service)
        self._input_subscriptions = []
        for robot in self._robots:
            self._input_subscriptions.append(self.create_subscription(
                FrontierStateSnapshot, f'/{robot}/fl_dag/frontier_states',
                self._on_state, 100,
            ))
            self._input_subscriptions.append(self.create_subscription(
                SelectorDecision, f'/{robot}/fl_dag/selector_decisions',
                self._on_decision, 100,
            ))
            self._input_subscriptions.append(self.create_subscription(
                GraphSummary, f'/{robot}/fl_dag/graph_summary',
                self._on_graph_summary, 100,
            ))
            self._input_subscriptions.append(self.create_subscription(
                FrontierCandidateArray, f'/{robot}/explore/frontier_candidates',
                lambda msg, r=robot: self._on_detector_frontiers(r, msg), 100,
            ))
        self.create_subscription(
            Float32, '/evaluation/coverage_ratio', self._on_coverage, 20
        )
        self.create_subscription(
            RobotMissionState, '/fl_dag/mission_states', self._on_mission_state, 100
        )
        self.create_subscription(
            RobotActivity, '/evaluation/robot_activity', self._on_activity, 100
        )
        self.create_subscription(
            SelectorDecision, '/fl_dag/allocator_started',
            self._on_allocator_started, STATE_QOS,
        )
        self.create_timer(1.0, self._check)

    @staticmethod
    def _parse_blackouts(value: str):
        windows = []
        for item in value.split(','):
            if not item.strip():
                continue
            start, end = item.split('-', 1)
            windows.append((float(start), float(end)))
        return windows

    def _on_state(self, msg: FrontierStateSnapshot) -> None:
        active = sum(1 for frontier in msg.frontiers if not frontier.is_terminal)
        self._states[msg.robot_id] = active
        if msg.frontiers:
            self._seen_frontier = True

    def _on_detector_frontiers(
        self, robot: str, msg: FrontierCandidateArray
    ) -> None:
        self._detector_frontiers[robot] = len(msg.frontiers)
        if msg.frontiers:
            self._seen_frontier = True

    def _on_decision(self, msg: SelectorDecision) -> None:
        if msg.decision_type == SelectorDecision.STARTED:
            self._record_allocator_start(msg)
            self._active_goals.add(msg.robot_id)
        elif msg.decision_type in {
            SelectorDecision.COMPLETED,
            SelectorDecision.FAILED,
            SelectorDecision.RELEASED,
            SelectorDecision.CANCELLED_STALE,
        }:
            self._active_goals.discard(msg.robot_id)

    def _on_allocator_started(self, msg: SelectorDecision) -> None:
        if msg.decision_type != SelectorDecision.STARTED:
            return
        self._record_allocator_start(msg)

    def _record_allocator_start(self, msg: SelectorDecision) -> None:
        if msg.robot_id not in self._robots:
            return
        decision_time = stamp_to_float(msg.timestamp)
        if decision_time <= 0.0:
            decision_time = self.get_clock().now().nanoseconds * 1e-9
        previous = self._allocator_started_robots.get(msg.robot_id)
        if previous is None or decision_time < previous:
            self._allocator_started_robots[msg.robot_id] = decision_time
        if self._start is not None:
            if self._allocator_degraded:
                self._allocator_missing_robots = sorted(
                    set(self._robots) - set(self._allocator_started_robots)
                )
                if not self._allocator_missing_robots:
                    self._allocator_degraded = False
                    self._publish_run_state('ALLOCATOR_RECOVERED', {
                        'allocator_start_time': self._start,
                        'allocator_robot_ids': sorted(
                            self._allocator_started_robots
                        ),
                    })
                    self.get_logger().info(
                        'Allocator recovered: every robot has now accepted a Nav2 goal'
                    )
            return
        if len(self._allocator_started_robots) < len(self._robots):
            return
        self._start = max(self._allocator_started_robots.values())
        self._publish_run_state('ALLOCATOR_STARTED', {
            'allocator_start_time': self._start,
            'allocator_robot_ids': sorted(self._allocator_started_robots),
        })
        self.get_logger().info(
            'Completion timer started after every robot accepted a Nav2 goal '
            f'at t={self._start:.6f}'
        )

    def _start_degraded_allocator(self) -> bool:
        if (
            not self._team_ready or
            not self._allocator_started_robots or
            not bool(
                self.get_parameter(
                    'continue_on_partial_allocator_start'
                ).value
            )
        ):
            return False
        self._start = max(self._allocator_started_robots.values())
        self._allocator_degraded = True
        self._allocator_degraded_ever = True
        self._allocator_missing_robots = sorted(
            set(self._robots) - set(self._allocator_started_robots)
        )
        self._publish_run_state('ALLOCATOR_DEGRADED', {
            'allocator_start_time': self._start,
            'allocator_robot_ids': sorted(self._allocator_started_robots),
            'missing_robot_ids': self._allocator_missing_robots,
        })
        self.get_logger().warning(
            'Allocator startup timeout reached, but exploration will continue '
            'with active robots; missing STARTED from '
            f'{self._allocator_missing_robots}'
        )
        return True

    def _on_graph_summary(self, msg: GraphSummary) -> None:
        self._pending_gaps[msg.robot_id] = int(msg.missing_parent_count)

    def _on_coverage(self, msg: Float32) -> None:
        self._coverage = max(0.0, min(1.0, float(msg.data)))
        self._coverage_received = True

    def _on_mission_state(self, msg: RobotMissionState) -> None:
        if msg.run_id != self._run_id or msg.robot_id not in self._robots:
            return
        self._mission_states[msg.robot_id] = {
            'state': int(msg.state),
            'distance_to_start': float(msg.distance_to_start),
            'return_attempt': int(msg.return_attempt),
            'detail': msg.detail,
        }

    def _on_activity(self, msg: RobotActivity) -> None:
        if msg.run_id != self._run_id or msg.robot_id not in self._robots:
            return
        if msg.is_stalled:
            self._stalled_robots.add(msg.robot_id)
            self._ever_stalled_robots.add(msg.robot_id)
        else:
            self._stalled_robots.discard(msg.robot_id)

    def _in_blackout_or_settling(self, elapsed: float) -> bool:
        if self._profile != 'N4':
            return False
        settle = float(self.get_parameter('reconnect_settle_time').value)
        for start, end in self._blackouts:
            if start <= elapsed <= end:
                return True
            if end < elapsed < end + settle:
                return True
        return False

    def _team_components_ready(self) -> bool:
        if len(self._detector_frontiers) < len(self._robots):
            return False
        if sum(self._detector_frontiers.get(robot, 0) for robot in self._robots) <= 0:
            return False
        nav_ready_robots = []
        for robot in self._robots:
            mission = self._mission_states.get(robot)
            if mission is None or int(mission['state']) != RobotMissionState.EXPLORING:
                return False
            nav_state = self._nav_lifecycle_states.get(robot)
            client = self._nav_clients.get(robot)
            if (
                client is not None and client.server_is_ready() and
                (
                    nav_state is None or
                    nav_state == State.PRIMARY_STATE_ACTIVE
                )
            ):
                nav_ready_robots.append(robot)
        if bool(
            self.get_parameter('continue_on_partial_allocator_start').value
        ):
            return bool(nav_ready_robots)
        return len(nav_ready_robots) == len(self._robots)

    def _poll_nav_lifecycle_states(self, now: float) -> None:
        timeout = max(0.1, float(
            self.get_parameter('nav_state_request_timeout_seconds').value
        ))
        for robot, client in self._nav_state_clients.items():
            pending = self._nav_state_futures.get(robot)
            if pending is not None:
                future, requested_at = pending
                if not future.done() and now - requested_at < timeout:
                    continue
                if not future.done():
                    future.cancel()
                self._nav_state_futures.pop(robot, None)
            if not client.service_is_ready():
                continue
            future = client.call_async(GetState.Request())
            self._nav_state_futures[robot] = (future, now)
            future.add_done_callback(
                lambda done, robot_id=robot: self._on_nav_state(
                    robot_id, done
                )
            )

    def _on_nav_state(self, robot: str, future) -> None:
        try:
            if future.cancelled():
                return
            response = future.result()
            self._nav_lifecycle_states[robot] = int(
                response.current_state.id
            )
        except Exception as exc:
            self.get_logger().warning(
                f'Failed to read Nav2 lifecycle state for {robot}: {exc}'
            )
        finally:
            pending = self._nav_state_futures.get(robot)
            if pending is not None and pending[0] is future:
                self._nav_state_futures.pop(robot, None)

    def _update_team_readiness(self, now: float) -> None:
        if self._team_ready or not self._team_components_ready():
            return
        self._team_ready = True
        self._team_ready_at = now
        msg = Bool()
        msg.data = True
        self._team_ready_pub.publish(msg)
        self._publish_run_state('TEAM_READY', {
            'team_ready_time': now,
            'robots': self._robots,
            'detector_frontiers_by_robot': self._detector_frontiers,
            'nav_ready_robot_ids': sorted(
                robot for robot, client in self._nav_clients.items()
                if (
                    client.server_is_ready() and
                    self._nav_lifecycle_states.get(robot) in {
                        None, State.PRIMARY_STATE_ACTIVE,
                    }
                )
            ),
        })
        self.get_logger().info(
            'Team ready: every robot has initial pose, an active frontier '
            'detector, at least one robot has a ready NavigateToPose server, '
            'and at least one team frontier is available'
        )

    def _report_startup_wait(self, reason: str, now: float) -> None:
        period = max(1.0, float(
            self.get_parameter('startup_wait_log_period_seconds').value
        ))
        if (
            self._last_startup_wait_reason == reason and
            self._last_startup_wait_log_at is not None and
            now - self._last_startup_wait_log_at < period
        ):
            return
        self._last_startup_wait_reason = reason
        self._last_startup_wait_log_at = now
        missing_detectors = sorted(
            set(self._robots) - set(self._detector_frontiers)
        )
        missing_allocators = sorted(
            set(self._robots) - set(self._allocator_started_robots)
        )
        self._publish_run_state('STARTUP_WAITING', {
            'reason': reason,
            'team_ready': self._team_ready,
            'detector_frontiers_by_robot': self._detector_frontiers,
            'missing_detector_robot_ids': missing_detectors,
            'allocator_robot_ids': sorted(self._allocator_started_robots),
            'missing_allocator_robot_ids': missing_allocators,
        })
        self.get_logger().warning(
            f'Startup still waiting ({reason}); exploration will not be '
            'stopped. '
            f'missing_detectors={missing_detectors}, '
            f'missing_allocators={missing_allocators}, '
            f'frontiers={self._detector_frontiers}'
        )

    def _handle_allocator_start_timeout(self, now: float) -> bool:
        if self._start_degraded_allocator():
            return True
        reason = (
            'waiting_for_allocator'
            if self._team_ready else 'team_not_ready'
        )
        self._report_startup_wait(reason, now)
        return False

    def _no_frontier_ready(self, now: float) -> bool:
        if not bool(self.get_parameter('stop_on_no_frontiers').value):
            return False
        if (
            not self._seen_frontier or
            len(self._states) < len(self._robots) or
            len(self._detector_frontiers) < len(self._robots)
        ):
            return False
        if (
            any(self._states.values()) or
            any(self._detector_frontiers.values()) or
            self._active_goals or
            any(self._pending_gaps.values())
        ):
            self._no_frontier_since = None
            return False
        elapsed = now - self._start
        if self._in_blackout_or_settling(elapsed):
            self._no_frontier_since = None
            return False
        if self._no_frontier_since is None:
            self._no_frontier_since = now
            return False
        hold = float(self.get_parameter('no_frontier_hold_time').value)
        return now - self._no_frontier_since >= hold

    def _coverage_ready(self, threshold: float) -> bool:
        return self._coverage_received and self._coverage >= threshold

    def _no_frontier_completion_allowed(self, threshold: float) -> bool:
        return (
            self._coverage_ready(threshold) or
            not bool(self.get_parameter('success_requires_coverage').value)
        )

    def _check(self) -> None:
        if self._finished:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0.0:
            return
        if self._clock_started_at is None:
            self._clock_started_at = now
        self._poll_nav_lifecycle_states(now)
        self._update_team_readiness(now)
        if self._exploration_complete:
            self._check_return_phase(now)
            return
        if self._start is None:
            start_timeout = float(
                self.get_parameter('allocator_start_timeout_seconds').value
            )
            wait_started_at = (
                self._team_ready_at
                if self._team_ready and self._team_ready_at is not None
                else self._clock_started_at
            )
            if (
                start_timeout > 0.0 and
                now - wait_started_at >= start_timeout
            ):
                if not self._handle_allocator_start_timeout(now):
                    return
            else:
                return
        elapsed = now - self._start
        grace = float(self.get_parameter('startup_grace_seconds').value)
        threshold = float(self.get_parameter('coverage_threshold').value)
        timeout = float(self.get_parameter('timeout_seconds').value)
        if (
            bool(self.get_parameter('fail_on_robot_stall').value) and
            self._stalled_robots.intersection(
                self._allocator_started_robots
            )
        ):
            self._begin_completion(False, 'navigation_deadlock', now)
        elif elapsed >= grace and self._coverage_ready(threshold):
            self._begin_completion(True, 'coverage_reached', now)
        elif elapsed >= grace and self._no_frontier_ready(now):
            if self._no_frontier_completion_allowed(threshold):
                self._begin_completion(True, 'no_frontiers', now)
        elif elapsed >= timeout:
            self._begin_completion(False, 'timeout', now)

    def _stop_service(self, request, response):
        del request
        now = self.get_clock().now().nanoseconds * 1e-9
        if not self._finished and not self._exploration_complete:
            self._begin_completion(False, 'manual_stop', now)
        response.success = True
        response.message = 'run stop requested'
        return response

    def _publish_run_state(self, state: str, values: dict | None = None) -> None:
        msg = String()
        msg.data = json.dumps({
            'state': state,
            'run_id': self._run_id,
            **(values or {}),
        })
        self._publisher.publish(msg)

    def _begin_completion(self, success: bool, reason: str, now: float) -> None:
        if self._exploration_complete:
            return
        self._exploration_complete = True
        self._exploration_complete_at = now
        self._exploration_success = bool(success)
        self._exploration_stop_reason = reason
        completion_time = max(0.0, now - self._start) if self._start is not None else 0.0
        self._publish_run_state('EXPLORATION_COMPLETE', {
            'success': bool(success),
            'stop_reason': reason,
            'allocator_start_time': self._start,
            'exploration_complete_time': now,
            'complete_time': completion_time,
            'completion_time_s': completion_time,
        })
        self.get_logger().info(
            f'Exploration complete: {reason}; completion_time={completion_time:.3f} s. '
            'Waiting for robots to return to their initial poses.'
        )
        if not bool(self.get_parameter('wait_for_return').value):
            self._finish(now, True, 'return_not_required')

    def _check_return_phase(self, now: float) -> None:
        terminal_states = {
            RobotMissionState.RETURNED, RobotMissionState.RETURN_FAILED,
        }
        states = {
            robot: int(values['state'])
            for robot, values in self._mission_states.items()
            if robot in self._robots
        }
        if len(states) == len(self._robots) and all(
            state in terminal_states for state in states.values()
        ):
            return_success = all(
                state == RobotMissionState.RETURNED for state in states.values()
            )
            reason = 'all_robots_returned' if return_success else 'robot_return_failed'
            self._finish(now, return_success, reason)
            return
        timeout = float(self.get_parameter('return_timeout_seconds').value)
        if timeout > 0.0 and now - self._exploration_complete_at >= timeout:
            self._finish(now, False, 'return_timeout')

    def _finish(self, now: float, return_success: bool, return_reason: str) -> None:
        if self._finished:
            return
        self._finished = True
        completion_time = (
            max(0.0, self._exploration_complete_at - self._start)
            if self._start is not None else 0.0
        )
        return_duration = max(0.0, now - self._exploration_complete_at)
        total_duration = max(0.0, now - self._start) if self._start is not None else 0.0
        result = {
            'run_id': self._run_id,
            'success': bool(self._exploration_success and return_success),
            'exploration_success': self._exploration_success,
            'return_success': bool(return_success),
            'stop_reason': self._exploration_stop_reason,
            'return_stop_reason': return_reason,
            'allocator_start_time': self._start,
            'exploration_complete_time': self._exploration_complete_at,
            'complete_time': completion_time,
            'completion_time_s': completion_time,
            'duration': completion_time,
            'return_duration_s': return_duration,
            'total_duration_s': total_duration,
            'final_coverage_ratio': self._coverage,
            'active_frontiers_by_robot': self._states,
            'detector_frontiers_by_robot': self._detector_frontiers,
            'nav2_lifecycle_states_by_robot': self._nav_lifecycle_states,
            'active_nav_goals': sorted(self._active_goals),
            'allocator_started_robots': sorted(self._allocator_started_robots),
            'allocator_degraded': self._allocator_degraded,
            'allocator_degraded_ever': self._allocator_degraded_ever,
            'allocator_missing_robots': self._allocator_missing_robots,
            'team_ready': self._team_ready,
            'team_ready_time': self._team_ready_at,
            'pending_causal_gaps_by_robot': self._pending_gaps,
            'mission_states_by_robot': self._mission_states,
            'stalled_robots': sorted(self._ever_stalled_robots),
        }
        target = Path(self._directory) / 'run_result.yaml'
        temp = target.with_suffix('.yaml.tmp')
        temp.write_text(json.dumps(result, indent=2, sort_keys=True), encoding='utf-8')
        temp.replace(target)
        self._publish_run_state('FINISHED', result)
        self.get_logger().info(
            f'Experiment finished: {self._exploration_stop_reason}; {return_reason}'
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ExperimentSupervisorNode()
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
