import csv

from fl_dag_msgs.msg import SelectorDecision
from nav_msgs.msg import Odometry
import rclpy
from rclpy.parameter import Parameter

from fl_dag_eval.robot_activity_monitor_node import RobotActivityMonitorNode


def odom(timestamp: float, x: float, y: float = 0.0) -> Odometry:
    msg = Odometry()
    msg.header.stamp.sec = int(timestamp)
    msg.header.stamp.nanosec = int((timestamp - int(timestamp)) * 1e9)
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    return msg


def test_activity_monitor_detects_stall_and_splits_return_distance(tmp_path):
    rclpy.init(args=[
        '--ros-args',
        '-p', f'output_dir:={tmp_path}',
        '-p', 'run_id:=activity_run',
        '-p', 'robots:=tb1',
    ])
    node = RobotActivityMonitorNode()
    node.set_parameters([
        Parameter('stationary_timeout_seconds', Parameter.Type.DOUBLE, 5.0),
    ])
    try:
        node._start_monitoring(10.0)
        node._states['tb1']['active_frontier'] = 'frontier-1'
        node._on_odom('tb1', odom(10.0, 0.0))
        node._on_odom('tb1', odom(11.0, 0.5))
        assert node._states['tb1']['distance_exploration'] == 0.5

        node._states['tb1']['phase'] = 'returning'
        node._on_odom('tb1', odom(12.0, 0.0))
        assert node._states['tb1']['distance_return'] == 0.5

        node._states['tb1']['phase'] = 'exploring'
        node._states['tb1']['last_motion_time'] = 11.0
        node._now = lambda: 17.0
        node._sample()
        assert node._states['tb1']['is_stalled'] is True
        assert node._states['tb1']['stall_events'] == 1
    finally:
        node.destroy_node()
        rclpy.shutdown()

    with (tmp_path / 'activity_run' / 'robot_stall_events.csv').open(
        newline='', encoding='utf-8'
    ) as handle:
        rows = list(csv.DictReader(handle))
    assert rows[0]['robot_id'] == 'tb1'
    assert rows[0]['detail'] == 'stationary_with_active_goal'


def test_activity_monitor_only_starts_after_all_goals_are_accepted(tmp_path):
    rclpy.init(args=[
        '--ros-args',
        '-p', f'output_dir:={tmp_path}',
        '-p', 'run_id:=team_start_run',
        '-p', 'robots:=tb1,tb2',
    ])
    node = RobotActivityMonitorNode()
    try:
        selected = SelectorDecision()
        selected.robot_id = 'tb1'
        selected.decision_type = SelectorDecision.SELECTED
        selected.frontier_id = 'frontier-1'
        selected.timestamp.sec = 10
        node._on_decision(selected)
        assert node._allocator_start is None
        assert node._states['tb1']['active_frontier'] == ''

        started = SelectorDecision()
        started.robot_id = 'tb1'
        started.decision_type = SelectorDecision.STARTED
        started.frontier_id = 'frontier-1'
        started.timestamp.sec = 11
        node._on_decision(started)
        assert node._allocator_start is None
        assert node._states['tb1']['active_frontier'] == 'frontier-1'

        peer_started = SelectorDecision()
        peer_started.robot_id = 'tb2'
        peer_started.decision_type = SelectorDecision.STARTED
        peer_started.frontier_id = 'frontier-2'
        peer_started.timestamp.sec = 12
        node._on_decision(peer_started)
        assert node._allocator_start == 12.0
        assert all(
            state['phase'] == 'exploring'
            for state in node._states.values()
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()
