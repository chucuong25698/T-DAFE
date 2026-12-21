import copy
import time

from fl_dag.nodes.completion_region_estimator_node import CompletionRegionEstimatorNode
from fl_dag.nodes.frontier_selector_node import FrontierSelectorNode
from fl_dag.nodes.growth_direction_estimator_node import GrowthDirectionEstimatorNode
from fl_dag.nodes.territory_aware_selector_node import TerritoryAwareSelectorNode
from fl_dag_msgs.msg import (
    DecisionTrace, FrontierEntity, FrontierStateSnapshot, GrowthDirection,
    SelectorDecision, TerritorySummary,
)
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid

from fl_dag.nodes.common import STATE_QOS


def spin_until(nodes, predicate, timeout=4.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        for node in nodes:
            rclpy.spin_once(node, timeout_sec=0.01)
        if predicate():
            return True
    return False


def frontier(frontier_id, x, y, state=FrontierEntity.CANDIDATE, completed_by=''):
    msg = FrontierEntity()
    msg.frontier_id = frontier_id
    msg.pose.header.frame_id = 'tb1/map'
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.orientation.w = 1.0
    msg.confidence = 0.8
    msg.current_state = state
    msg.completed_by = completed_by
    msg.created_by = completed_by or 'tb1'
    msg.is_terminal = state == FrontierEntity.COMPLETED
    return msg


def snapshot():
    msg = FrontierStateSnapshot()
    msg.robot_id = 'tb1'
    msg.frontiers = [
        frontier('done-1', 0.0, 0.0, FrontierEntity.COMPLETED, 'tb1'),
        frontier('done-2', 1.0, 0.0, FrontierEntity.COMPLETED, 'tb1'),
        frontier('candidate', 1.4, 0.0),
    ]
    return msg


def free_map():
    grid = OccupancyGrid()
    grid.header.frame_id = 'tb1/map'
    grid.info.width = 25
    grid.info.height = 25
    grid.info.resolution = 1.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [0] * (25 * 25)
    return grid


def test_completion_and_growth_estimators_publish_typed_outputs():
    rclpy.init()
    completion = CompletionRegionEstimatorNode()
    growth = GrowthDirectionEstimatorNode()
    probe = Node('t_dafe_estimator_probe')
    territories = []
    growth_vectors = []
    publisher = probe.create_publisher(FrontierStateSnapshot, '/fl_dag/frontier_states', STATE_QOS)
    probe.create_subscription(TerritorySummary, '/t_dafe/territory', territories.append, 10)
    probe.create_subscription(
        GrowthDirection, '/t_dafe/growth_direction',
        growth_vectors.append, 10,
    )
    nodes = [probe, completion, growth]
    try:
        publisher.publish(snapshot())
        assert spin_until(
            nodes,
            lambda: any(item.completion_frontier_count == 2 for item in territories) and
            any(item.direction.x > 0.9 for item in growth_vectors),
        )
        assert territories[-1].robot_id == 'tb1'
    finally:
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.shutdown()


def test_territory_selector_publishes_decision_trace_and_selector_decision():
    rclpy.init()
    selector = TerritoryAwareSelectorNode()
    probe = Node('t_dafe_selector_probe')
    traces = []
    decisions = []
    state_pub = probe.create_publisher(FrontierStateSnapshot, '/fl_dag/frontier_states', STATE_QOS)
    territory_pub = probe.create_publisher(TerritorySummary, '/t_dafe/territory', 10)
    growth_pub = probe.create_publisher(GrowthDirection, '/t_dafe/growth_direction', 10)
    probe.create_subscription(DecisionTrace, '/t_dafe/decision_trace', traces.append, 10)
    probe.create_subscription(SelectorDecision, '/fl_dag/selector_decisions', decisions.append, 10)
    nodes = [probe, selector]
    try:
        state_pub.publish(snapshot())
        territory = TerritorySummary()
        territory.robot_id = 'tb1'
        territory.region_sigma = 1.0
        territory.influence_centers = [frontier('x', 0.0, 0.0).pose.pose.position]
        territory.completed_frontier_ids = ['done-1']
        territory_pub.publish(territory)
        growth = GrowthDirection()
        growth.robot_id = 'tb1'
        growth.direction.x = 1.0
        growth.origin.x = 1.0
        growth.confidence = 1.0
        growth_pub.publish(growth)
        assert spin_until(
            nodes,
            lambda: (
                selector._frontiers and selector._territories and
                selector._growth
            ),
        )
        selector._map = free_map()
        selector._robot_pose = lambda: (0.0, 0.0)
        selector._maybe_send_goal = lambda _: True
        selector._select()
        assert spin_until(nodes, lambda: traces and decisions)
        assert any(trace.frontier_id == 'candidate' for trace in traces)
        assert decisions[-1].frontier_id == 'candidate'
    finally:
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.shutdown()


def test_territory_selector_skips_failed_and_cooldown_frontiers():
    rclpy.init()
    selector = TerritoryAwareSelectorNode()
    try:
        failed = frontier('failed', 0.1, 0.0, FrontierEntity.FAILED)
        candidate = frontier('candidate', 1.0, 0.0, FrontierEntity.CANDIDATE)

        assert not selector._eligible(failed)
        assert selector._eligible(candidate)

        selector._mark_failed_frontier(candidate.frontier_id)
        assert not selector._eligible(candidate)
    finally:
        selector.destroy_node()
        rclpy.shutdown()


def test_territory_selector_does_not_commit_assignment_without_nav2():
    rclpy.init()
    selector = TerritoryAwareSelectorNode()
    try:
        selector._frontiers = {
            'candidate': frontier('candidate', 1.0, 0.0),
        }
        selector._map = free_map()
        selector._robot_pose = lambda: (0.0, 0.0)
        selector._maybe_send_goal = lambda _: False
        selector._select()
        assert selector._current_frontier == ''
        assert selector._allocator_started is False
    finally:
        selector.destroy_node()
        rclpy.shutdown()


def test_territory_selector_never_sends_goal_to_fully_known_frontier():
    rclpy.init()
    selector = TerritoryAwareSelectorNode()
    sent = []
    try:
        deep = frontier('deep-free', 12.5, 12.5)
        selector._frontiers = {deep.frontier_id: deep}
        selector._map = free_map()
        selector._robot_pose = lambda: (0.0, 0.0)
        selector._maybe_send_goal = lambda item: sent.append(item) or True
        selector._select()
        assert sent == []
        assert selector._current_frontier == ''
    finally:
        selector.destroy_node()
        rclpy.shutdown()


def test_territory_selector_uses_remote_frontier_when_local_pipeline_is_empty():
    rclpy.init()
    selector = TerritoryAwareSelectorNode()
    try:
        remote = frontier('remote-candidate', 2.0, 0.0)
        remote.pose.header.frame_id = 'tb2/map'
        selector._frontiers = {remote.frontier_id: remote}
        selector._map = free_map()
        selector._robot_pose = lambda: (0.0, 0.0)
        selector._maybe_send_goal = lambda _: True

        def localize(item, allow_foreign=False):
            if not allow_foreign:
                return None
            output = copy.deepcopy(item)
            output.pose.header.frame_id = 'tb1/map'
            return output

        selector._localize_frontier = localize
        selector._select()
        assert selector._current_frontier == remote.frontier_id
    finally:
        selector.destroy_node()
        rclpy.shutdown()


def test_selectors_wait_for_team_readiness():
    rclpy.init()
    territory = TerritoryAwareSelectorNode()
    basic = FrontierSelectorNode()
    try:
        territory._frontiers = {
            'candidate': frontier('candidate', 1.0, 0.0),
        }
        basic._frontiers = {
            'candidate': frontier('candidate', 1.0, 0.0),
        }
        territory._robot_pose = lambda: (0.0, 0.0)
        basic._robot_pose = lambda: (0.0, 0.0)
        territory._team_ready = False
        basic._team_ready = False
        territory._select()
        basic._select()
        assert territory._current_frontier == ''
        assert basic._current_frontier == ''
    finally:
        basic.destroy_node()
        territory.destroy_node()
        rclpy.shutdown()


def test_territory_selector_expands_too_close_goal():
    rclpy.init()
    selector = TerritoryAwareSelectorNode()
    try:
        close = frontier('close', 0.02, 0.0)
        adjusted, changed = selector._ensure_min_goal_distance(close, (0.0, 0.0))
        assert changed
        assert adjusted.frontier_id == close.frontier_id
        assert abs(adjusted.pose.pose.position.x - 0.50) < 1e-6
        assert abs(adjusted.pose.pose.position.y) < 1e-6

        far = frontier('far', 1.0, 0.0)
        unchanged, changed = selector._ensure_min_goal_distance(far, (0.0, 0.0))
        assert not changed
        assert unchanged.pose.pose.position.x == far.pose.pose.position.x
    finally:
        selector.destroy_node()
        rclpy.shutdown()


def test_basic_selector_expands_too_close_goal():
    rclpy.init()
    selector = FrontierSelectorNode()
    try:
        close = frontier('close', 0.0, -0.02)
        adjusted, changed = selector._ensure_min_goal_distance(close, (0.0, 0.0))
        assert changed
        assert adjusted.frontier_id == close.frontier_id
        assert abs(adjusted.pose.pose.position.x) < 1e-6
        assert abs(adjusted.pose.pose.position.y + 0.50) < 1e-6

        far = frontier('far', 0.0, -1.0)
        unchanged, changed = selector._ensure_min_goal_distance(far, (0.0, 0.0))
        assert not changed
        assert unchanged.pose.pose.position.y == far.pose.pose.position.y
    finally:
        selector.destroy_node()
        rclpy.shutdown()
