import time

from fl_dag.nodes.dag_block_builder_node import DAGBlockBuilderNode
from fl_dag.nodes.dag_event_replay_node import DAGEventReplayNode
from fl_dag.nodes.dag_sync_node import DAGSyncNode
from fl_dag.nodes.dag_store_node import DAGStoreNode
from fl_dag.nodes.frontier_intake_node import FrontierIntakeNode
from fl_dag.nodes.frontier_lifecycle_node import FrontierLifecycleNode
from fl_dag.nodes.frontier_free_space_validator_node import (
    FrontierFreeSpaceValidatorNode,
)
from fl_dag.nodes.frontier_state_inference_node import FrontierStateInferenceNode
from explore_lite_msgs.msg import FrontierCandidate, FrontierCandidateArray
from fl_dag_msgs.msg import (
    DAGAck, DAGBlock, FrontierEntity, FrontierEvent, FrontierObservation,
    FrontierStateSnapshot,
)
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy

from fl_dag.nodes.common import (
    CANDIDATE_QOS, EVENT_QOS, MAP_QOS, OBSERVATION_QOS, STATE_QOS,
)


def spin_until(nodes, predicate, timeout=4.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        for node in nodes:
            rclpy.spin_once(node, timeout_sec=0.01)
        if predicate():
            return True
    return False


def test_frontier_candidate_qos_retains_latest_detector_snapshot():
    assert CANDIDATE_QOS.durability == DurabilityPolicy.TRANSIENT_LOCAL
    assert CANDIDATE_QOS.depth == 1


def test_dag_sync_retries_until_every_peer_acknowledges_block():
    rclpy.init()
    node = DAGSyncNode()

    class CapturePublisher:
        def __init__(self):
            self.messages = []

        def publish(self, msg):
            self.messages.append(msg)

    capture = CapturePublisher()
    node._tx_blocks = capture
    node._expected_peers = {'tb2'}
    block = DAGBlock()
    block.block_id = 'terminal-block'
    block.robot_id = 'tb1'
    block.payload_bytes = 128
    try:
        node._on_local(block)
        assert len(capture.messages) == 1
        assert 'terminal-block' in node._pending_acks

        node._retry_unacked()
        assert len(capture.messages) == 2

        ack = DAGAck()
        ack.block_id = 'terminal-block'
        ack.ack_robot_id = 'tb2'
        ack.accepted = True
        node._on_ack(ack)
        assert node._pending_acks == {}

        node._retry_unacked()
        assert len(capture.messages) == 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_late_frontier_intake_receives_retained_detector_snapshot():
    rclpy.init()
    probe = Node('retained_candidate_probe')
    publisher = probe.create_publisher(
        FrontierCandidateArray, '/explore/frontier_candidates', CANDIDATE_QOS
    )
    map_publisher = probe.create_publisher(
        OccupancyGrid, '/map', MAP_QOS
    )
    observations = []
    raw_events = []
    applied_events = []
    snapshots = []
    probe.create_subscription(
        FrontierObservation,
        '/fl_dag/frontier_observations',
        observations.append,
        OBSERVATION_QOS,
    )
    probe.create_subscription(
        FrontierEvent, '/fl_dag/events/raw', raw_events.append, EVENT_QOS
    )
    probe.create_subscription(
        FrontierEvent, '/fl_dag/events/applied', applied_events.append, EVENT_QOS
    )
    probe.create_subscription(
        FrontierStateSnapshot,
        '/fl_dag/frontier_states',
        snapshots.append,
        STATE_QOS,
    )
    candidates = FrontierCandidateArray()
    candidates.header.frame_id = 'tb1/map'
    candidates.robot_id = 'tb1'
    candidate = FrontierCandidate()
    candidate.detector_local_id = 'late-join'
    candidate.centroid.x = 1.0
    candidate.centroid.y = 2.0
    candidate.confidence = 1.0
    candidates.frontiers = [candidate]
    grid = OccupancyGrid()
    grid.header.frame_id = 'tb1/map'
    grid.info.width = 5
    grid.info.height = 5
    grid.info.resolution = 1.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [-1] * 25
    map_publisher.publish(grid)
    publisher.publish(candidates)

    nodes = [probe]
    try:
        intake = FrontierIntakeNode()
        nodes.append(intake)
        assert spin_until(nodes, lambda: bool(observations))

        lifecycle = FrontierLifecycleNode()
        nodes.append(lifecycle)
        assert spin_until(
            nodes,
            lambda: any(
                event.event_type == FrontierEvent.TYPE_OBSERVED
                for event in raw_events
            ),
        )

        replay = DAGEventReplayNode()
        nodes.append(replay)
        assert spin_until(nodes, lambda: bool(applied_events))

        inference = FrontierStateInferenceNode()
        nodes.append(inference)
        assert spin_until(
            nodes,
            lambda: any(
                frontier.current_state == FrontierEntity.CANDIDATE
                for snapshot in snapshots
                for frontier in snapshot.frontiers
            ),
        )
    finally:
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.shutdown()


def test_observation_reaches_candidate_state_through_block_pipeline():
    rclpy.init()
    lifecycle = FrontierLifecycleNode()
    builder = DAGBlockBuilderNode()
    store = DAGStoreNode()
    replay = DAGEventReplayNode()
    inference = FrontierStateInferenceNode()
    probe = Node('pipeline_probe')
    snapshots = []
    blocks = []
    publisher = probe.create_publisher(
        FrontierObservation, '/fl_dag/frontier_observations', OBSERVATION_QOS
    )
    probe.create_subscription(
        FrontierStateSnapshot, '/fl_dag/frontier_states', snapshots.append, 10
    )
    probe.create_subscription(DAGBlock, '/fl_dag/blocks/local', blocks.append, 10)
    observation = FrontierObservation()
    observation.header.frame_id = 'tb1/map'
    observation.robot_id = 'tb1'
    observation.frontier_id = 'frontier-test'
    observation.observation_type = FrontierObservation.OBSERVED
    observation.centroid.x = 1.0
    observation.centroid.y = 2.0
    observation.confidence = 1.0

    nodes = [probe, lifecycle, builder, store, replay, inference]
    try:
        publisher.publish(observation)
        assert spin_until(
            nodes,
            lambda: any(
                frontier.frontier_id == 'frontier-test' and
                frontier.current_state == FrontierEntity.CANDIDATE
                for snapshot in snapshots for frontier in snapshot.frontiers
            ),
        )
        assert spin_until(nodes, lambda: len(blocks) >= 1, timeout=3.0)
        assert [event.event_type for event in blocks[0].events] == [0, 1]
    finally:
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.shutdown()


def test_fully_known_frontier_becomes_completed_through_live_pipeline():
    rclpy.init()
    intake = FrontierIntakeNode()
    lifecycle = FrontierLifecycleNode()
    replay = DAGEventReplayNode()
    inference = FrontierStateInferenceNode()
    validator = FrontierFreeSpaceValidatorNode()
    probe = Node('free_space_pipeline_probe')
    snapshots = []
    candidate_pub = probe.create_publisher(
        FrontierCandidateArray, '/explore/frontier_candidates', CANDIDATE_QOS
    )
    map_pub = probe.create_publisher(OccupancyGrid, '/map', MAP_QOS)
    probe.create_subscription(
        FrontierStateSnapshot,
        '/fl_dag/frontier_states',
        snapshots.append,
        STATE_QOS,
    )
    grid = OccupancyGrid()
    grid.header.frame_id = 'tb1/map'
    grid.info.width = 25
    grid.info.height = 25
    grid.info.resolution = 1.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [0] * (25 * 25)
    candidates = FrontierCandidateArray()
    candidates.header.frame_id = 'tb1/map'
    candidates.robot_id = 'tb1'
    candidate = FrontierCandidate()
    candidate.detector_local_id = 'fully-known'
    candidate.centroid.x = 12.5
    candidate.centroid.y = 12.5
    candidate.confidence = 1.0
    candidates.frontiers = [candidate]
    grid.data[12 * 25 + 20] = 100
    nodes = [probe, intake, lifecycle, replay, inference, validator]
    try:
        map_pub.publish(grid)
        candidate_pub.publish(candidates)
        assert spin_until(
            nodes,
            lambda: any(
                frontier.current_state == FrontierEntity.COMPLETED and
                frontier.is_terminal
                for snapshot in snapshots
                for frontier in snapshot.frontiers
            ),
            timeout=5.0,
        )
    finally:
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.shutdown()
