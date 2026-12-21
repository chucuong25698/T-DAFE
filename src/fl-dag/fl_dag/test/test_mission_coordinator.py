import json

from geometry_msgs.msg import PoseStamped
from fl_dag_msgs.msg import RobotMissionState
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String

from fl_dag.nodes.mission_coordinator_node import MissionCoordinatorNode


def test_only_supervisor_completion_triggers_return_and_at_home_ack():
    rclpy.init()
    node = MissionCoordinatorNode()
    node.set_parameters([
        Parameter('return_delay_s', Parameter.Type.DOUBLE, 0.0),
        Parameter('return_tolerance_m', Parameter.Type.DOUBLE, 0.30),
    ])
    try:
        node._initial_pose = PoseStamped()
        startup_wait = String()
        startup_wait.data = json.dumps({
            'run_id': 'debug_run',
            'state': 'STARTUP_WAITING',
            'reason': 'team_not_ready',
        })
        node._on_run_state(startup_wait)
        assert node._return_requested_at is None
        assert node._state != RobotMissionState.EXPLORATION_COMPLETE

        peer = RobotMissionState()
        peer.run_id = 'debug_run'
        peer.robot_id = 'tb2'
        peer.state = RobotMissionState.EXPLORATION_COMPLETE
        node._on_peer_state(peer)
        assert node._return_requested_at is None

        run_state = String()
        run_state.data = json.dumps({
            'run_id': 'debug_run',
            'state': 'EXPLORATION_COMPLETE',
            'stop_reason': 'coverage_reached',
        })
        node._on_run_state(run_state)
        assert node._return_requested_at is not None
        assert node._state == RobotMissionState.EXPLORATION_COMPLETE

        node._distance_to_start = lambda: 0.10
        node._now = lambda: node._return_requested_at + 1.0
        node._tick()
        assert node._state == RobotMissionState.RETURNED
        assert node._detail == 'already_at_initial_pose'
    finally:
        node.destroy_node()
        rclpy.shutdown()
