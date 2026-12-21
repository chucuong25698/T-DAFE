import json

from fl_dag_msgs.msg import RobotMissionState, SelectorDecision
from lifecycle_msgs.msg import State
import rclpy
from rclpy.parameter import Parameter

from fl_dag_eval.experiment_supervisor_node import ExperimentSupervisorNode


def decision(
    robot_id: str, timestamp: float, decision_type=SelectorDecision.STARTED
) -> SelectorDecision:
    msg = SelectorDecision()
    msg.robot_id = robot_id
    msg.decision_type = decision_type
    msg.timestamp.sec = int(timestamp)
    msg.timestamp.nanosec = int((timestamp - int(timestamp)) * 1e9)
    return msg


def test_completion_time_starts_after_every_robot_has_active_goal(tmp_path):
    rclpy.init()
    node = ExperimentSupervisorNode()
    node._run_id = 'timing_run'
    node._robots = ['tb1', 'tb2']
    node._directory = tmp_path
    try:
        assert bool(node.get_parameter('fail_on_robot_stall').value) is True
        node._on_decision(decision(
            'tb2', 100.0, SelectorDecision.SELECTED
        ))
        assert node._start is None
        node._on_decision(decision('tb2', 100.0))
        assert node._start is None
        node._on_allocator_started(decision('tb1', 90.0))
        assert node._start == 100.0

        node._begin_completion(True, 'coverage_reached', 130.0)
        node._mission_states = {
            'tb1': {'state': RobotMissionState.RETURNED},
            'tb2': {'state': RobotMissionState.RETURNED},
        }
        node._check_return_phase(140.0)

        result = json.loads((tmp_path / 'run_result.yaml').read_text())
        assert result['allocator_start_time'] == 100.0
        assert result['complete_time'] == 30.0
        assert result['completion_time_s'] == 30.0
        assert result['duration'] == 30.0
        assert result['return_duration_s'] == 10.0
        assert result['total_duration_s'] == 40.0
        assert result['return_success'] is True
    finally:
        node.destroy_node()
        rclpy.shutdown()


class ReadyClient:
    def __init__(self, ready: bool):
        self.ready = ready

    def server_is_ready(self):
        return self.ready


class CapturePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class PendingFuture:
    def __init__(self):
        self.cancelled_value = False
        self.callback = None

    def done(self):
        return False

    def cancel(self):
        self.cancelled_value = True

    def cancelled(self):
        return self.cancelled_value

    def add_done_callback(self, callback):
        self.callback = callback


class LifecycleClient:
    def __init__(self):
        self.calls = 0
        self.last_future = None

    def service_is_ready(self):
        return True

    def call_async(self, request):
        del request
        self.calls += 1
        self.last_future = PendingFuture()
        return self.last_future


class FixedTime:
    def __init__(self, seconds: float):
        self.nanoseconds = int(seconds * 1e9)


class FixedClock:
    def __init__(self, seconds: float):
        self._time = FixedTime(seconds)

    def now(self):
        return self._time


def test_nav_lifecycle_poll_retries_a_lost_service_request(tmp_path):
    rclpy.init()
    node = ExperimentSupervisorNode()
    node._robots = ['tb1']
    node._directory = tmp_path
    client = LifecycleClient()
    expired = PendingFuture()
    node._nav_state_clients = {'tb1': client}
    node._nav_state_futures = {'tb1': (expired, 10.0)}
    try:
        node._poll_nav_lifecycle_states(14.0)
        assert expired.cancelled_value is True
        assert client.calls == 1
        assert node._nav_state_futures['tb1'][0] is client.last_future
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_team_readiness_requires_every_robot_nav_pose_and_frontier(tmp_path):
    rclpy.init()
    node = ExperimentSupervisorNode()
    node._run_id = 'ready_run'
    node._robots = ['tb1', 'tb2']
    node._directory = tmp_path
    node._nav_clients = {
        'tb1': ReadyClient(True),
        'tb2': ReadyClient(False),
    }
    node._detector_frontiers = {'tb1': 2, 'tb2': 1}
    node._nav_lifecycle_states = {
        'tb1': State.PRIMARY_STATE_ACTIVE,
        'tb2': State.PRIMARY_STATE_ACTIVE,
    }
    node._mission_states = {
        'tb1': {'state': RobotMissionState.EXPLORING},
        'tb2': {'state': RobotMissionState.EXPLORING},
    }
    try:
        assert node._team_components_ready() is True
        node.set_parameters([
            Parameter(
                'continue_on_partial_allocator_start',
                Parameter.Type.BOOL,
                False,
            ),
        ])
        assert node._team_components_ready() is False
        node._nav_clients['tb2'].ready = True
        assert node._team_components_ready() is True
        node._nav_lifecycle_states['tb2'] = State.PRIMARY_STATE_INACTIVE
        assert node._team_components_ready() is False
        node._nav_lifecycle_states['tb2'] = State.PRIMARY_STATE_ACTIVE
        del node._nav_lifecycle_states['tb2']
        assert node._team_components_ready() is True
        node.set_parameters([
            Parameter(
                'continue_on_partial_allocator_start',
                Parameter.Type.BOOL,
                True,
            ),
        ])
        node._detector_frontiers['tb2'] = 0
        assert node._team_components_ready() is True
        node._detector_frontiers['tb1'] = 0
        assert node._team_components_ready() is False
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_failed_run_inputs_now_release_team_and_never_complete_startup(tmp_path):
    rclpy.init()
    node = ExperimentSupervisorNode()
    node._run_id = 'wall_5_r3_s2_B6_N3_fix1'
    node._robots = ['tb1', 'tb2', 'tb3']
    node._directory = tmp_path
    node._nav_clients = {
        robot: ReadyClient(True) for robot in node._robots
    }
    node._detector_frontiers = {'tb1': 1, 'tb2': 3, 'tb3': 3}
    node._nav_lifecycle_states = {
        'tb1': State.PRIMARY_STATE_ACTIVE,
        'tb3': State.PRIMARY_STATE_ACTIVE,
    }
    node._mission_states = {
        robot: {'state': RobotMissionState.EXPLORING}
        for robot in node._robots
    }
    team_ready_capture = CapturePublisher()
    run_state_capture = CapturePublisher()
    node._team_ready_pub = team_ready_capture
    node._publisher = run_state_capture
    try:
        node._update_team_readiness(37.0)
        assert node._team_ready is True
        assert team_ready_capture.messages[-1].data is True

        assert node._handle_allocator_start_timeout(157.0) is False
        assert node._exploration_complete is False
        payload = json.loads(run_state_capture.messages[-1].data)
        assert payload['state'] == 'STARTUP_WAITING'
        assert payload['reason'] == 'waiting_for_allocator'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_detector_frontiers_block_no_frontier_completion(tmp_path):
    rclpy.init()
    node = ExperimentSupervisorNode()
    node._run_id = 'frontier_guard_run'
    node._robots = ['tb1', 'tb2']
    node._directory = tmp_path
    node._start = 10.0
    node._seen_frontier = True
    node._states = {'tb1': 0, 'tb2': 0}
    node._pending_gaps = {'tb1': 0, 'tb2': 0}
    node._detector_frontiers = {'tb1': 1, 'tb2': 0}
    try:
        assert node._no_frontier_ready(20.0) is False
        node._detector_frontiers['tb1'] = 0
        assert node._no_frontier_ready(20.0) is False
        assert node._no_frontier_ready(46.0) is True
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_low_coverage_cannot_complete_on_no_frontiers(tmp_path):
    rclpy.init()
    node = ExperimentSupervisorNode()
    node._run_id = 'coverage_guard_run'
    node._robots = []
    node._directory = tmp_path
    node.set_parameters([
        Parameter(
            'success_requires_coverage', Parameter.Type.BOOL, True
        ),
    ])
    try:
        node._coverage_received = True
        node._coverage = 0.42
        assert node._no_frontier_completion_allowed(0.90) is False
        node._coverage = 0.90
        assert node._no_frontier_completion_allowed(0.90) is True
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_completion_without_allocator_never_uses_supervisor_start_time(tmp_path):
    rclpy.init()
    node = ExperimentSupervisorNode()
    node._run_id = 'no_allocator_run'
    node._robots = []
    node._directory = tmp_path
    try:
        node._clock_started_at = 10.0
        node._begin_completion(False, 'allocator_not_started', 130.0)
        node._finish(135.0, False, 'return_not_started')
        result = json.loads((tmp_path / 'run_result.yaml').read_text())
        assert result['allocator_start_time'] is None
        assert result['completion_time_s'] == 0.0
        assert result['duration'] == 0.0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_partial_allocator_start_continues_exploration_and_can_recover(tmp_path):
    rclpy.init()
    node = ExperimentSupervisorNode()
    node._run_id = 'degraded_allocator_run'
    node._robots = ['tb1', 'tb2']
    node._directory = tmp_path
    node._team_ready = True
    try:
        node._record_allocator_start(decision('tb1', 50.0))
        assert node._start is None
        assert node._start_degraded_allocator() is True
        assert node._start == 50.0
        assert node._exploration_complete is False
        assert node._allocator_degraded is True
        assert node._allocator_missing_robots == ['tb2']

        node._record_allocator_start(decision('tb2', 70.0))
        assert node._allocator_degraded is False
        assert node._allocator_degraded_ever is True
        assert node._allocator_missing_robots == []
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_team_not_ready_timeout_keeps_waiting_without_completing(
    tmp_path, monkeypatch
):
    rclpy.init()
    node = ExperimentSupervisorNode()
    node._run_id = 'startup_wait_run'
    node._robots = ['tb1', 'tb2']
    node._directory = tmp_path
    node._clock_started_at = 10.0
    monkeypatch.setattr(node, 'get_clock', lambda: FixedClock(131.0))
    monkeypatch.setattr(node, '_poll_nav_lifecycle_states', lambda now: None)
    monkeypatch.setattr(node, '_update_team_readiness', lambda now: None)
    try:
        node._check()
        assert node._start is None
        assert node._exploration_complete is False
        assert node._finished is False
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_allocator_timeout_without_any_goal_does_not_stop_exploration(
    tmp_path, monkeypatch
):
    rclpy.init()
    node = ExperimentSupervisorNode()
    node._run_id = 'allocator_wait_run'
    node._robots = ['tb1', 'tb2']
    node._directory = tmp_path
    node._team_ready = True
    node._team_ready_at = 10.0
    monkeypatch.setattr(node, 'get_clock', lambda: FixedClock(131.0))
    monkeypatch.setattr(node, '_poll_nav_lifecycle_states', lambda now: None)
    try:
        node._check()
        assert node._start is None
        assert node._exploration_complete is False
        assert node._finished is False
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_active_robot_stall_uses_protocol_stop_reason(
    tmp_path, monkeypatch
):
    rclpy.init()
    node = ExperimentSupervisorNode()
    node._run_id = 'stalled_run'
    node._robots = ['tb1']
    node._directory = tmp_path
    node._start = 10.0
    node._allocator_started_robots = {'tb1': 10.0}
    node._stalled_robots = {'tb1'}
    node._ever_stalled_robots = {'tb1'}
    monkeypatch.setattr(node, 'get_clock', lambda: FixedClock(80.0))
    monkeypatch.setattr(node, '_poll_nav_lifecycle_states', lambda now: None)
    monkeypatch.setattr(node, '_update_team_readiness', lambda now: None)
    try:
        node._check()
        assert node._exploration_complete is True
        assert node._exploration_success is False
        assert node._exploration_stop_reason == 'navigation_deadlock'
    finally:
        node.destroy_node()
        rclpy.shutdown()
