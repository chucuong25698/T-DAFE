import math

from fl_dag_msgs.msg import DecisionTrace, SelectorDecision
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .common import robot_list, run_directory, stamp_to_float
from .csv_writer import CsvWriter


class CoordinationMetricsNode(Node):
    def __init__(self) -> None:
        super().__init__('coordination_metrics')
        self.declare_parameter('run_id', 'debug_run')
        self.declare_parameter('output_dir', 'results')
        self.declare_parameter('robots', 'tb1,tb2,tb3')
        self.declare_parameter('duplicate_radius', 0.5)
        self._run_id = str(self.get_parameter('run_id').value)
        self._radius = float(self.get_parameter('duplicate_radius').value)
        directory = run_directory(self.get_parameter('output_dir').value, self._run_id)
        self._writer = CsvWriter(directory / 'coordination_metrics.csv', [
            'run_id', 'robot_id', 'sim_time', 'decision_type', 'frontier_id',
            'goal_x', 'goal_y', 'duplicate', 'stale_correction',
            'cause_event_id', 'cause_block_id', 'distance_total', 'detail',
        ])
        self._selector_writer = CsvWriter(directory / 'selector_decisions.csv', [
            'run_id', 'robot_id', 'sim_time', 'decision_type', 'frontier_id',
            'goal_x', 'goal_y', 'goal_frame_id', 'cause_event_id',
            'cause_block_id', 'detail',
        ])
        self._navigation_writer = CsvWriter(directory / 'navigation_metrics.csv', [
            'run_id', 'robot_id', 'sim_time', 'decision_type', 'frontier_id',
            'goal_start_time', 'goal_duration_s', 'distance_at_start',
            'distance_at_end', 'goal_travel_distance', 'wasted_travel_distance',
            'duplicate_assignment', 'assignment_conflict_duration_s',
            'stale_navigation', 'recovery_triggered', 'recovery_correction',
            'cancellation_correct', 'navigation_success', 'navigation_failure',
            'cause_event_id', 'cause_block_id', 'detail',
        ])
        self._trace_writer = CsvWriter(directory / 'decision_traces.csv', [
            'run_id', 'robot_id', 'sim_time', 'decision_type', 'selected',
            'goal_sent', 'frontier_id', 'canonical_frontier_id', 'goal_x',
            'goal_y', 'goal_frame_id', 'score', 'info_gain', 'travel_cost',
            'lifecycle_risk', 'duplicate_penalty', 'missing_uncertainty_penalty',
            'stale_penalty', 'failure_history_penalty', 'region_penalty',
            'heading_penalty', 'path_overlap_penalty', 'path_overlap_available',
            'path_overlap_ratio', 'assignment_solver', 'candidate_count',
            'robot_count', 'cause_event_id', 'cause_block_id', 'reason',
        ])
        self._odom_writer = CsvWriter(directory / 'odometry_metrics.csv', [
            'run_id', 'robot_id', 'sim_time', 'pose_x', 'pose_y',
            'distance_total', 'active_frontier_id',
        ])
        self._active_goals = {}
        self._goal_context = {}
        self._conflict_started = {}
        self._last_pose = {}
        self._latest_pose = {}
        self._distance = {robot: 0.0 for robot in robot_list(self.get_parameter('robots').value)}
        self._input_subscriptions = []
        for robot in self._distance:
            self._input_subscriptions.append(self.create_subscription(
                SelectorDecision, f'/{robot}/fl_dag/selector_decisions',
                self._on_decision, 100,
            ))
            self._input_subscriptions.append(self.create_subscription(
                Odometry, f'/{robot}/odom',
                lambda msg, r=robot: self._on_odom(r, msg), 100,
            ))
            self._input_subscriptions.append(self.create_subscription(
                DecisionTrace, f'/{robot}/t_dafe/decision_trace',
                self._on_trace, 200,
            ))
        self.create_timer(1.0, self._sample_odometry)

    def _on_odom(self, robot: str, msg: Odometry) -> None:
        current = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        previous = self._last_pose.get(robot)
        if previous is not None:
            self._distance[robot] += math.hypot(current[0] - previous[0], current[1] - previous[1])
        self._last_pose[robot] = current
        self._latest_pose[robot] = current

    def _sample_odometry(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        if now <= 0.0:
            return
        for robot, pose in sorted(self._latest_pose.items()):
            active = self._active_goals.get(robot)
            self._odom_writer.write({
                'run_id': self._run_id,
                'robot_id': robot,
                'sim_time': now,
                'pose_x': pose[0],
                'pose_y': pose[1],
                'distance_total': self._distance.get(robot, 0.0),
                'active_frontier_id': active[2] if active else '',
            })

    @staticmethod
    def _conflict_key(robot_a: str, robot_b: str):
        return tuple(sorted((robot_a, robot_b)))

    def _close_conflicts(self, robot: str, sim_time: float) -> float:
        durations = []
        for key, started in list(self._conflict_started.items()):
            if robot not in key:
                continue
            durations.append(max(0.0, sim_time - started))
            del self._conflict_started[key]
        return max(durations, default=0.0)

    def _on_decision(self, msg: SelectorDecision) -> None:
        sim_time = stamp_to_float(msg.timestamp)
        x = msg.goal_pose.pose.position.x
        y = msg.goal_pose.pose.position.y
        duplicate = 0
        conflict_duration = 0.0
        if msg.decision_type == SelectorDecision.SELECTED:
            conflicts = [
                robot for robot, goal in self._active_goals.items()
                if robot != msg.robot_id and math.hypot(x - goal[0], y - goal[1]) <= self._radius
            ]
            duplicate = int(bool(conflicts))
            for robot in conflicts:
                self._conflict_started.setdefault(
                    self._conflict_key(robot, msg.robot_id), sim_time
                )
            self._active_goals[msg.robot_id] = (x, y, msg.frontier_id)
            self._goal_context[msg.robot_id] = {
                'frontier_id': msg.frontier_id,
                'start_time': sim_time,
                'start_distance': self._distance.get(msg.robot_id, 0.0),
                'duplicate': duplicate,
            }
        elif msg.decision_type in {
            SelectorDecision.COMPLETED, SelectorDecision.FAILED,
            SelectorDecision.RELEASED, SelectorDecision.CANCELLED_STALE,
        }:
            self._active_goals.pop(msg.robot_id, None)
            conflict_duration = self._close_conflicts(msg.robot_id, sim_time)
        context = self._goal_context.get(msg.robot_id, {})
        start_time = float(context.get('start_time', sim_time))
        start_distance = float(
            context.get('start_distance', self._distance.get(msg.robot_id, 0.0))
        )
        end_distance = self._distance.get(msg.robot_id, 0.0)
        goal_travel = max(0.0, end_distance - start_distance)
        terminal = msg.decision_type in {
            SelectorDecision.COMPLETED, SelectorDecision.FAILED,
            SelectorDecision.RELEASED, SelectorDecision.CANCELLED_STALE,
        }
        recovery_triggered = int(bool(msg.cause_event_id or msg.cause_block_id))
        stale = int(msg.decision_type == SelectorDecision.CANCELLED_STALE)
        recovery_correction = int(bool(stale and recovery_triggered))
        wasted = goal_travel if msg.decision_type in {
            SelectorDecision.FAILED, SelectorDecision.CANCELLED_STALE,
        } else 0.0
        self._writer.write({
            'run_id': self._run_id,
            'robot_id': msg.robot_id,
            'sim_time': sim_time,
            'decision_type': msg.decision_type,
            'frontier_id': msg.frontier_id,
            'goal_x': x,
            'goal_y': y,
            'duplicate': duplicate,
            'stale_correction': int(msg.decision_type == SelectorDecision.CANCELLED_STALE),
            'cause_event_id': msg.cause_event_id,
            'cause_block_id': msg.cause_block_id,
            'distance_total': self._distance.get(msg.robot_id, 0.0),
            'detail': msg.detail,
        })
        self._selector_writer.write({
            'run_id': self._run_id,
            'robot_id': msg.robot_id,
            'sim_time': sim_time,
            'decision_type': msg.decision_type,
            'frontier_id': msg.frontier_id,
            'goal_x': x,
            'goal_y': y,
            'goal_frame_id': msg.goal_pose.header.frame_id,
            'cause_event_id': msg.cause_event_id,
            'cause_block_id': msg.cause_block_id,
            'detail': msg.detail,
        })
        self._navigation_writer.write({
            'run_id': self._run_id,
            'robot_id': msg.robot_id,
            'sim_time': sim_time,
            'decision_type': msg.decision_type,
            'frontier_id': msg.frontier_id,
            'goal_start_time': start_time,
            'goal_duration_s': max(0.0, sim_time - start_time) if terminal else 0.0,
            'distance_at_start': start_distance,
            'distance_at_end': end_distance,
            'goal_travel_distance': goal_travel,
            'wasted_travel_distance': wasted,
            'duplicate_assignment': int(context.get('duplicate', duplicate)),
            'assignment_conflict_duration_s': conflict_duration,
            'stale_navigation': stale,
            'recovery_triggered': recovery_triggered,
            'recovery_correction': recovery_correction,
            'cancellation_correct': recovery_correction,
            'navigation_success': int(msg.decision_type == SelectorDecision.COMPLETED),
            'navigation_failure': int(msg.decision_type == SelectorDecision.FAILED),
            'cause_event_id': msg.cause_event_id,
            'cause_block_id': msg.cause_block_id,
            'detail': msg.detail,
        })
        if terminal:
            self._goal_context.pop(msg.robot_id, None)

    def _on_trace(self, msg: DecisionTrace) -> None:
        self._trace_writer.write({
            'run_id': self._run_id,
            'robot_id': msg.robot_id,
            'sim_time': stamp_to_float(msg.timestamp),
            'decision_type': msg.decision_type,
            'selected': int(msg.selected),
            'goal_sent': int(msg.goal_sent),
            'frontier_id': msg.frontier_id,
            'canonical_frontier_id': msg.canonical_frontier_id,
            'goal_x': msg.goal_pose.pose.position.x,
            'goal_y': msg.goal_pose.pose.position.y,
            'goal_frame_id': msg.goal_pose.header.frame_id,
            'score': msg.score,
            'info_gain': msg.info_gain,
            'travel_cost': msg.travel_cost,
            'lifecycle_risk': msg.lifecycle_risk,
            'duplicate_penalty': msg.duplicate_penalty,
            'missing_uncertainty_penalty': msg.missing_uncertainty_penalty,
            'stale_penalty': msg.stale_penalty,
            'failure_history_penalty': msg.failure_history_penalty,
            'region_penalty': msg.region_penalty,
            'heading_penalty': msg.heading_penalty,
            'path_overlap_penalty': msg.path_overlap_penalty,
            'path_overlap_available': int(msg.path_overlap_available),
            'path_overlap_ratio': msg.path_overlap_ratio,
            'assignment_solver': msg.assignment_solver,
            'candidate_count': msg.candidate_count,
            'robot_count': msg.robot_count,
            'cause_event_id': msg.cause_event_id,
            'cause_block_id': msg.cause_block_id,
            'reason': msg.reason,
        })

    def destroy_node(self):
        self._writer.close()
        self._selector_writer.close()
        self._navigation_writer.close()
        self._trace_writer.close()
        self._odom_writer.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CoordinationMetricsNode()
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
