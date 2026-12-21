import json
import math

from fl_dag_msgs.msg import RobotActivity, RobotMissionState, SelectorDecision
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from .common import STATE_QOS, robot_list, run_directory, stamp_to_float
from .csv_writer import CsvWriter


ACTIVITY_FIELDS = [
    'run_id', 'robot_id', 'sim_time', 'phase', 'is_moving', 'is_stalled',
    'stationary_duration_s', 'max_stationary_duration_s',
    'distance_exploration_m', 'distance_return_m', 'distance_total_m',
    'moving_time_s', 'stationary_time_s', 'average_speed_mps',
    'distance_to_start_m', 'stall_event_count', 'active_frontier_id', 'detail',
]


def _new_robot_state():
    return {
        'phase': 'waiting_allocator',
        'last_pose': None,
        'motion_anchor_pose': None,
        'initial_pose': None,
        'last_odom_time': None,
        'last_motion_time': None,
        'distance_exploration': 0.0,
        'distance_return': 0.0,
        'moving_time': 0.0,
        'stationary_time': 0.0,
        'max_stationary': 0.0,
        'is_moving': False,
        'is_stalled': False,
        'stall_events': 0,
        'active_frontier': '',
        'distance_to_start': -1.0,
        'detail': '',
    }


class RobotActivityMonitorNode(Node):
    """Detect stationary robots and persist per-robot motion statistics."""

    def __init__(self) -> None:
        super().__init__('robot_activity_monitor')
        self.declare_parameter('run_id', 'debug_run')
        self.declare_parameter('output_dir', 'results')
        self.declare_parameter('robots', 'tb1,tb2,tb3')
        dynamic_double = ParameterDescriptor(dynamic_typing=True)
        self.declare_parameter('movement_epsilon_m', 0.02, dynamic_double)
        self.declare_parameter('stationary_timeout_seconds', 60.0, dynamic_double)
        self.declare_parameter('activity_sample_period_s', 1.0, dynamic_double)

        self._run_id = str(self.get_parameter('run_id').value)
        self._robots = robot_list(self.get_parameter('robots').value)
        self._allocator_start = None
        self._allocator_started_robots = {}
        self._finished = False
        self._states = {robot: _new_robot_state() for robot in self._robots}
        directory = run_directory(self.get_parameter('output_dir').value, self._run_id)
        self._activity_writer = CsvWriter(directory / 'robot_activity.csv', ACTIVITY_FIELDS)
        self._stall_writer = CsvWriter(directory / 'robot_stall_events.csv', [
            'run_id', 'robot_id', 'sim_time', 'stationary_duration_s',
            'active_frontier_id', 'detail',
        ])
        self._publisher = self.create_publisher(
            RobotActivity, '/evaluation/robot_activity', 100
        )
        self._input_subscriptions = []
        for robot in self._robots:
            self._input_subscriptions.append(self.create_subscription(
                Odometry, f'/{robot}/odom',
                lambda msg, r=robot: self._on_odom(r, msg), 100,
            ))
            self._input_subscriptions.append(self.create_subscription(
                SelectorDecision, f'/{robot}/fl_dag/selector_decisions',
                self._on_decision, 100,
            ))
        self.create_subscription(
            RobotMissionState, '/fl_dag/mission_states', self._on_mission_state, 100
        )
        self.create_subscription(
            SelectorDecision, '/fl_dag/allocator_started',
            self._on_allocator_started, STATE_QOS,
        )
        self.create_subscription(String, '/evaluation/run_state', self._on_run_state, 20)
        self.create_timer(
            float(self.get_parameter('activity_sample_period_s').value),
            self._sample,
        )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _start_monitoring(self, timestamp: float) -> None:
        if self._allocator_start is not None and timestamp >= self._allocator_start:
            return
        previous_start = self._allocator_start
        self._allocator_start = timestamp
        for state in self._states.values():
            state['phase'] = 'exploring'
            if (
                state['last_motion_time'] is None or
                state['last_motion_time'] == previous_start
            ):
                state['last_motion_time'] = timestamp

    def _on_decision(self, msg: SelectorDecision) -> None:
        if msg.robot_id not in self._states:
            return
        timestamp = stamp_to_float(msg.timestamp)
        state = self._states[msg.robot_id]
        if msg.decision_type == SelectorDecision.STARTED:
            self._record_robot_started(
                msg.robot_id, timestamp if timestamp > 0.0 else self._now()
            )
            state['active_frontier'] = msg.frontier_id
        elif msg.decision_type in {
            SelectorDecision.COMPLETED, SelectorDecision.FAILED,
            SelectorDecision.RELEASED, SelectorDecision.CANCELLED_STALE,
        }:
            state['active_frontier'] = ''

    def _on_allocator_started(self, msg: SelectorDecision) -> None:
        timestamp = stamp_to_float(msg.timestamp)
        self._record_robot_started(
            msg.robot_id, timestamp if timestamp > 0.0 else self._now()
        )

    def _record_robot_started(self, robot: str, timestamp: float) -> None:
        if robot not in self._states:
            return
        previous = self._allocator_started_robots.get(robot)
        if previous is None or timestamp < previous:
            self._allocator_started_robots[robot] = timestamp
        if len(self._allocator_started_robots) == len(self._robots):
            self._start_monitoring(max(self._allocator_started_robots.values()))

    def _on_run_state(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if payload.get('run_id') not in {None, '', self._run_id}:
            return
        state = payload.get('state')
        if state in {'ALLOCATOR_STARTED', 'ALLOCATOR_DEGRADED'}:
            self._start_monitoring(float(payload.get('allocator_start_time') or self._now()))
        elif state == 'EXPLORATION_COMPLETE':
            for robot_state in self._states.values():
                robot_state['phase'] = 'returning'
                robot_state['is_stalled'] = False
                robot_state['active_frontier'] = ''
        elif state == 'FINISHED':
            self._finished = True
            now = self._now()
            for robot, robot_state in self._states.items():
                self._publish_and_write(robot, robot_state, now, 0.0)

    def _on_mission_state(self, msg: RobotMissionState) -> None:
        if msg.run_id != self._run_id or msg.robot_id not in self._states:
            return
        state = self._states[msg.robot_id]
        state['distance_to_start'] = float(msg.distance_to_start)
        state['detail'] = msg.detail
        if msg.state == RobotMissionState.RETURNING:
            state['phase'] = 'returning'
        elif msg.state == RobotMissionState.RETURNED:
            state['phase'] = 'returned'
            state['is_stalled'] = False
            self._publish_and_write(msg.robot_id, state, self._now(), 0.0)
        elif msg.state == RobotMissionState.RETURN_FAILED:
            state['phase'] = 'return_failed'
            state['is_stalled'] = False
            self._publish_and_write(msg.robot_id, state, self._now(), 0.0)

    def _on_odom(self, robot: str, msg: Odometry) -> None:
        state = self._states[robot]
        now = stamp_to_float(msg.header.stamp)
        if now <= 0.0:
            now = self._now()
        pose = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))
        if state['initial_pose'] is None:
            state['initial_pose'] = pose
            state['motion_anchor_pose'] = pose
        previous_pose = state['last_pose']
        previous_time = state['last_odom_time']
        state['last_pose'] = pose
        state['last_odom_time'] = now
        if previous_pose is None or previous_time is None:
            return
        dt = max(0.0, now - previous_time)
        distance = math.hypot(pose[0] - previous_pose[0], pose[1] - previous_pose[1])
        epsilon = float(self.get_parameter('movement_epsilon_m').value)
        noise_floor = 1e-4
        moving = distance >= noise_floor
        state['is_moving'] = moving
        if moving:
            if state['phase'] == 'exploring':
                state['distance_exploration'] += distance
            elif state['phase'] in {'returning', 'returned', 'return_failed'}:
                state['distance_return'] += distance
            state['moving_time'] += dt
        elif self._allocator_start is not None and not self._finished:
            state['stationary_time'] += dt
        anchor = state['motion_anchor_pose']
        if (
            anchor is None or
            math.hypot(pose[0] - anchor[0], pose[1] - anchor[1]) >=
            max(epsilon, noise_floor)
        ):
            state['motion_anchor_pose'] = pose
            state['last_motion_time'] = now
            state['is_stalled'] = False
        initial = state['initial_pose']
        if initial is not None:
            state['distance_to_start'] = math.hypot(
                pose[0] - initial[0], pose[1] - initial[1]
            )

    def _sample(self) -> None:
        now = self._now()
        if now <= 0.0:
            return
        timeout = float(self.get_parameter('stationary_timeout_seconds').value)
        for robot, state in self._states.items():
            stationary = 0.0
            if (
                state['phase'] == 'exploring' and
                self._allocator_start is not None and
                state['last_motion_time'] is not None
            ):
                stationary = max(0.0, now - state['last_motion_time'])
            state['max_stationary'] = max(state['max_stationary'], stationary)
            should_stall = (
                not self._finished and state['phase'] == 'exploring' and
                timeout > 0.0 and stationary >= timeout
            )
            if should_stall and not state['is_stalled']:
                state['is_stalled'] = True
                state['stall_events'] += 1
                detail = (
                    'stationary_with_active_goal'
                    if state['active_frontier'] else 'stationary_without_assignment'
                )
                state['detail'] = detail
                self._stall_writer.write({
                    'run_id': self._run_id,
                    'robot_id': robot,
                    'sim_time': now,
                    'stationary_duration_s': stationary,
                    'active_frontier_id': state['active_frontier'],
                    'detail': detail,
                })
                self.get_logger().error(
                    f'Robot {robot} has been stationary for {stationary:.1f} s '
                    f'during exploration ({detail})'
                )
            self._publish_and_write(robot, state, now, stationary)

    def _publish_and_write(self, robot: str, state: dict, now: float, stationary: float) -> None:
        total_distance = state['distance_exploration'] + state['distance_return']
        elapsed = max(0.0, now - self._allocator_start) if self._allocator_start else 0.0
        average_speed = total_distance / elapsed if elapsed > 0.0 else 0.0
        values = {
            'run_id': self._run_id,
            'robot_id': robot,
            'sim_time': now,
            'phase': state['phase'],
            'is_moving': int(state['is_moving']),
            'is_stalled': int(state['is_stalled']),
            'stationary_duration_s': stationary,
            'max_stationary_duration_s': state['max_stationary'],
            'distance_exploration_m': state['distance_exploration'],
            'distance_return_m': state['distance_return'],
            'distance_total_m': total_distance,
            'moving_time_s': state['moving_time'],
            'stationary_time_s': state['stationary_time'],
            'average_speed_mps': average_speed,
            'distance_to_start_m': state['distance_to_start'],
            'stall_event_count': state['stall_events'],
            'active_frontier_id': state['active_frontier'],
            'detail': state['detail'],
        }
        self._activity_writer.write(values)
        msg = RobotActivity()
        msg.run_id = self._run_id
        msg.robot_id = robot
        msg.timestamp = self.get_clock().now().to_msg()
        msg.phase = state['phase']
        msg.is_moving = bool(state['is_moving'])
        msg.is_stalled = bool(state['is_stalled'])
        msg.stationary_duration_s = stationary
        msg.max_stationary_duration_s = state['max_stationary']
        msg.distance_exploration_m = state['distance_exploration']
        msg.distance_return_m = state['distance_return']
        msg.distance_total_m = total_distance
        msg.moving_time_s = state['moving_time']
        msg.stationary_time_s = state['stationary_time']
        msg.average_speed_mps = average_speed
        msg.distance_to_start_m = state['distance_to_start']
        msg.stall_event_count = int(state['stall_events'])
        msg.active_frontier_id = state['active_frontier']
        msg.detail = state['detail']
        self._publisher.publish(msg)

    def destroy_node(self):
        self._activity_writer.close()
        self._stall_writer.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotActivityMonitorNode()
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
