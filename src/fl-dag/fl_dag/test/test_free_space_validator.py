from explore_lite_msgs.msg import FrontierCandidate
from fl_dag.nodes.frontier_intake_node import FrontierIntakeNode
from fl_dag.nodes.frontier_free_space_validator_node import (
    FrontierFreeSpaceValidatorNode,
)
from fl_dag.nodes.frontier_lifecycle_node import FrontierLifecycleNode
from fl_dag.nodes.dag_viewer_node import DAGViewerNode
from fl_dag_msgs.msg import (
    FrontierEntity, FrontierEvent, FrontierObservation, FrontierStateSnapshot,
)
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
import rclpy


class CapturePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


def free_map():
    grid = OccupancyGrid()
    grid.header.frame_id = 'tb1/map'
    grid.info.width = 25
    grid.info.height = 25
    grid.info.resolution = 1.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [0] * (25 * 25)
    return grid


def candidate(frontier_id='deep-free', x=12.5, y=12.5):
    frontier = FrontierEntity()
    frontier.frontier_id = frontier_id
    frontier.pose.header.frame_id = 'tb1/map'
    frontier.pose.pose.position.x = x
    frontier.pose.pose.position.y = y
    frontier.pose.pose.orientation.w = 1.0
    frontier.current_state = FrontierEntity.CANDIDATE
    frontier.confidence = 1.0
    frontier.last_event_id = f'{frontier_id}-candidate-event'
    return frontier


def test_validator_completes_frontier_when_disk_has_no_unknown():
    rclpy.init()
    node = FrontierFreeSpaceValidatorNode()
    capture = CapturePublisher()
    node._publisher = capture
    snapshot = FrontierStateSnapshot()
    snapshot.frontiers = [
        candidate(),
        candidate('near-edge', 2.5, 2.5),
    ]
    try:
        node._on_map(free_map())
        node._on_snapshot(snapshot)
        node._validate()
        assert len(capture.messages) == 1
        assert capture.messages[0].frontier_id == 'deep-free'
        assert capture.messages[0].event_type == FrontierEvent.TYPE_COMPLETED
        assert capture.messages[0].state_after_event == FrontierEntity.COMPLETED
        assert capture.messages[0].parent_ids == [
            'deep-free-candidate-event'
        ]

        node._validate()
        assert len(capture.messages) == 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_completed_filter_frontier_is_rendered_red():
    rclpy.init()
    viewer = DAGViewerNode()
    capture = CapturePublisher()
    viewer._publisher = capture
    snapshot = FrontierStateSnapshot()
    completed = candidate()
    completed.current_state = FrontierEntity.COMPLETED
    completed.is_terminal = True
    snapshot.frontiers = [completed]
    try:
        viewer._on_snapshot(snapshot)
        marker = capture.messages[0].markers[1]
        assert marker.color.r == 1.0
        assert marker.color.g == 0.0
        assert marker.color.b == 0.0
        assert marker.scale.x == 0.25
        assert marker.pose.position.z == 0.0
    finally:
        viewer.destroy_node()
        rclpy.shutdown()


def test_invalidated_frontier_is_rendered_orange():
    rclpy.init()
    viewer = DAGViewerNode()
    capture = CapturePublisher()
    viewer._publisher = capture
    snapshot = FrontierStateSnapshot()
    invalidated = candidate()
    invalidated.current_state = FrontierEntity.INVALIDATED
    invalidated.is_terminal = True
    snapshot.frontiers = [invalidated]
    try:
        viewer._on_snapshot(snapshot)
        marker = capture.messages[0].markers[1]
        assert marker.color.r == 1.0
        assert marker.color.g == 0.45
        assert marker.color.b == 0.0
    finally:
        viewer.destroy_node()
        rclpy.shutdown()


def test_lifecycle_completes_missing_frontier_when_disk_has_no_unknown():
    rclpy.init()
    node = FrontierLifecycleNode()
    capture = CapturePublisher()
    node._publisher = capture
    observation = FrontierObservation()
    observation.header.frame_id = 'tb1/map'
    observation.frontier_id = 'disappeared-known'
    observation.observation_type = FrontierObservation.INVALIDATED
    observation.centroid.x = 12.5
    observation.centroid.y = 12.5
    observation.confidence = 1.0
    try:
        node._on_map(free_map())
        node._on_observation(observation)
        assert len(capture.messages) == 1
        assert capture.messages[0].event_type == FrontierEvent.TYPE_COMPLETED
        assert capture.messages[0].state_after_event == FrontierEntity.COMPLETED
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_validator_preserves_frontier_when_disk_contains_unknown():
    rclpy.init()
    node = FrontierFreeSpaceValidatorNode()
    capture = CapturePublisher()
    node._publisher = capture
    grid = free_map()
    grid.data[12 * 25 + 20] = -1
    snapshot = FrontierStateSnapshot()
    snapshot.frontiers = [candidate()]
    try:
        node._on_map(grid)
        node._on_snapshot(snapshot)
        node._validate()
        assert capture.messages == []
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_validator_can_complete_frontier_from_another_robot_frame():
    rclpy.init()
    node = FrontierFreeSpaceValidatorNode()
    capture = CapturePublisher()
    node._publisher = capture

    transform = TransformStamped()
    transform.header.frame_id = 'tb1/map'
    transform.child_frame_id = 'tb2/map'
    transform.transform.translation.x = 10.0
    transform.transform.translation.y = 10.0
    transform.transform.rotation.w = 1.0

    class TransformBuffer:
        def lookup_transform(self, target, source, stamp):
            assert target == 'tb1/map'
            assert source == 'tb2/map'
            return transform

    remote = candidate('remote-deep-free', 2.5, 2.5)
    remote.pose.header.frame_id = 'tb2/map'
    snapshot = FrontierStateSnapshot()
    snapshot.frontiers = [remote]
    try:
        node._tf_buffer = TransformBuffer()
        node._on_map(free_map())
        node._on_snapshot(snapshot)
        assert len(capture.messages) == 1
        assert capture.messages[0].frontier_id == 'remote-deep-free'
        assert capture.messages[0].state_after_event == FrontierEntity.COMPLETED
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_validator_completes_when_disk_contains_occupied_cells():
    rclpy.init()
    node = FrontierFreeSpaceValidatorNode()
    capture = CapturePublisher()
    node._publisher = capture
    grid = free_map()
    grid.data[12 * 25 + 20] = 100
    snapshot = FrontierStateSnapshot()
    snapshot.frontiers = [candidate()]
    try:
        node._on_map(grid)
        node._on_snapshot(snapshot)
        node._validate()
        assert len(capture.messages) == 1
        assert capture.messages[0].state_after_event == FrontierEntity.COMPLETED
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_intake_keeps_terminal_frontier_as_spatial_tombstone():
    rclpy.init()
    node = FrontierIntakeNode()
    detector_candidate = FrontierCandidate()
    detector_candidate.detector_local_id = 'detector-1'
    detector_candidate.centroid.x = 1.0
    detector_candidate.centroid.y = 2.0
    detector_candidate.confidence = 1.0
    try:
        first = node._tracker.update([detector_candidate])
        frontier_id = first[0].frontier_id

        terminal = candidate(frontier_id, 1.0, 2.0)
        terminal.current_state = FrontierEntity.COMPLETED
        terminal.is_terminal = True
        snapshot = FrontierStateSnapshot()
        snapshot.frontiers = [terminal]
        node._on_state(snapshot)

        assert node._tracker.update([], node._protected) == []
        assert node._tracker.update([], node._protected) == []
        detector_candidate.centroid.x = 1.1
        assert node._tracker.update(
            [detector_candidate], node._protected
        ) == []
        assert frontier_id in node._tracker.active_ids()
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_validator_reclassifies_invalidated_frontier_as_completed():
    rclpy.init()
    node = FrontierFreeSpaceValidatorNode()
    capture = CapturePublisher()
    node._publisher = capture
    invalidated = candidate('old-invalidated')
    invalidated.current_state = FrontierEntity.INVALIDATED
    invalidated.is_terminal = True
    snapshot = FrontierStateSnapshot()
    snapshot.frontiers = [invalidated]
    try:
        node._on_map(free_map())
        node._on_snapshot(snapshot)
        node._validate()
        assert len(capture.messages) == 1
        assert capture.messages[0].event_type == FrontierEvent.TYPE_COMPLETED
        assert capture.messages[0].state_after_event == FrontierEntity.COMPLETED
    finally:
        node.destroy_node()
        rclpy.shutdown()
