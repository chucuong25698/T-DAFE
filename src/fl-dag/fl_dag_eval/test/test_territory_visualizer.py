from fl_dag_eval.territory_visualizer_node import TerritoryVisualizerNode
from fl_dag_msgs.msg import (
    DecisionTrace, FrontierEntity, GrowthDirection, TerritorySummary,
)
import rclpy
from visualization_msgs.msg import Marker


def test_visualizer_builds_expected_marker_namespaces():
    rclpy.init()
    node = TerritoryVisualizerNode()
    try:
        frontier = FrontierEntity()
        frontier.frontier_id = 'f1'
        frontier.current_state = FrontierEntity.COMPLETED
        frontier.completed_by = 'tb1'
        frontier.pose.pose.position.x = 1.0
        frontier.pose.pose.position.y = 2.0
        frontier.pose.pose.orientation.w = 1.0
        node._frontiers[frontier.frontier_id] = frontier

        territory = TerritorySummary()
        territory.robot_id = 'tb1'
        territory.region_sigma = 1.0
        territory.influence_centers = [frontier.pose.pose.position]
        node._territories['tb1'] = territory

        growth = GrowthDirection()
        growth.robot_id = 'tb1'
        growth.origin.x = 1.0
        growth.origin.y = 2.0
        growth.direction.x = 1.0
        growth.confidence = 1.0
        node._growth['tb1'] = growth

        trace = DecisionTrace()
        trace.robot_id = 'tb1'
        trace.frontier_id = 'f1'
        trace.goal_pose = frontier.pose
        trace.region_penalty = 0.7
        trace.heading_penalty = 0.2
        node._traces['f1'] = trace

        territory_markers = node._build_territory_markers().markers
        cost_markers = node._build_cost_markers().markers
        namespaces = {marker.ns for marker in territory_markers + cost_markers}
        assert territory_markers[0].action == Marker.DELETEALL
        assert cost_markers[0].action == Marker.DELETEALL
        assert 'completed_points_tb1' in namespaces
        assert 'completion_region_tb1' in namespaces
        assert 'growth_direction_tb1' in namespaces
        assert 'territory_penalty_frontiers' in namespaces
        assert 'territory_penalty_labels' in namespaces
    finally:
        node.destroy_node()
        rclpy.shutdown()
