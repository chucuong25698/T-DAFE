from fl_dag.core import FrontierTracker
from fl_dag_msgs.msg import (
    FrontierEntity, FrontierObservation, FrontierStateSnapshot,
)
from explore_lite_msgs.msg import FrontierCandidate, FrontierCandidateArray
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray

from .common import (
    CANDIDATE_QOS, OBSERVATION_QOS, RELIABLE_QOS, STATE_QOS,
)


class FrontierIntakeNode(Node):
    def __init__(self) -> None:
        super().__init__('frontier_intake')
        self.declare_parameter('robot_id', 'tb1')
        self.declare_parameter('candidate_topic', 'explore/frontier_candidates')
        self.declare_parameter('observation_topic', 'fl_dag/frontier_observations')
        self.declare_parameter('state_topic', 'fl_dag/frontier_states')
        self.declare_parameter('marker_fallback_topic', 'explore/frontiers')
        self.declare_parameter('enable_marker_fallback', True)
        self.declare_parameter('match_radius', 0.5)
        self.declare_parameter('missing_cycles', 2)
        self.declare_parameter('startup_delay_s', 0.0)

        self._robot_id = str(self.get_parameter('robot_id').value)
        self._typed_seen = False
        self._input_subscriptions = []
        self._startup_timer = None
        self._tracker = FrontierTracker(
            self.get_parameter('match_radius').value,
            self.get_parameter('missing_cycles').value,
        )
        self._protected = set()
        self._publisher = self.create_publisher(
            FrontierObservation,
            str(self.get_parameter('observation_topic').value),
            OBSERVATION_QOS,
        )
        self.create_subscription(
            FrontierStateSnapshot,
            str(self.get_parameter('state_topic').value),
            self._on_state,
            STATE_QOS,
        )
        delay = max(0.0, float(self.get_parameter('startup_delay_s').value))
        if delay > 0.0:
            self._startup_timer = self.create_timer(
                delay, self._start_candidate_subscriptions
            )
        else:
            self._start_candidate_subscriptions()

    def _start_candidate_subscriptions(self) -> None:
        if self._input_subscriptions:
            return
        if self._startup_timer is not None:
            self._startup_timer.cancel()
        self._input_subscriptions.append(self.create_subscription(
            FrontierCandidateArray,
            str(self.get_parameter('candidate_topic').value),
            self._on_typed_candidates,
            CANDIDATE_QOS,
        ))
        if bool(self.get_parameter('enable_marker_fallback').value):
            self._input_subscriptions.append(self.create_subscription(
                MarkerArray,
                str(self.get_parameter('marker_fallback_topic').value),
                self._on_markers,
                RELIABLE_QOS,
            ))

    def _on_state(self, msg: FrontierStateSnapshot) -> None:
        self._protected = {
            frontier.frontier_id for frontier in msg.frontiers
            if (
                frontier.is_terminal or
                frontier.current_state in {
                    FrontierEntity.SELECTED,
                    FrontierEntity.RESERVED,
                    FrontierEntity.IN_PROGRESS,
                    FrontierEntity.COMPLETED,
                    FrontierEntity.INVALIDATED,
                    FrontierEntity.EXPIRED,
                    FrontierEntity.MERGED,
                }
            )
        }

    def _on_typed_candidates(self, msg: FrontierCandidateArray) -> None:
        self._typed_seen = True
        self._process_candidates(msg)

    def _process_candidates(self, msg: FrontierCandidateArray) -> None:
        for record in self._tracker.update(msg.frontiers, self._protected):
            output = FrontierObservation()
            output.header = msg.header
            output.robot_id = self._robot_id
            output.frontier_id = record.frontier_id
            output.detector_local_id = record.detector_local_id
            output.observation_type = int(record.observation_type)
            output.centroid.x = record.x
            output.centroid.y = record.y
            output.boundary = record.boundary
            output.size_m = record.size_m
            output.information_gain = record.information_gain
            output.detector_cost = record.detector_cost
            output.confidence = record.confidence
            output.ambiguous = record.ambiguous
            self._publisher.publish(output)

    def _on_markers(self, msg: MarkerArray) -> None:
        if self._typed_seen:
            return
        candidates = FrontierCandidateArray()
        candidates.robot_id = self._robot_id
        for marker in msg.markers:
            if marker.type != Marker.SPHERE or marker.action != Marker.ADD:
                continue
            if not candidates.header.frame_id:
                candidates.header = marker.header
            candidate = FrontierCandidate()
            candidate.detector_local_id = f'marker:{marker.id}'
            candidate.centroid = marker.pose.position
            candidate.detector_cost = 0.0
            candidate.confidence = 1.0
            candidates.frontiers.append(candidate)
        self._process_candidates(candidates)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FrontierIntakeNode()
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
