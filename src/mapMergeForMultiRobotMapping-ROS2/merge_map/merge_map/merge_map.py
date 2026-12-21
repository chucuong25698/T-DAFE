# Authors: Abdulkadir Ture
# Github : abdulkadrtr
# Enhanced: Multi-robot map merging with configurable number of robots

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
import numpy as np

def merge_maps(maps_list):
    """
    Merge multiple occupancy grid maps into a single merged map.
    
    Args:
        maps_list: List of OccupancyGrid messages to merge
        
    Returns:
        Merged OccupancyGrid message
    """
    if not maps_list or len(maps_list) == 0:
        return None
    
    if len(maps_list) == 1:
        return maps_list[0]
    
    # Calculate bounds for all maps
    min_x = min(m.info.origin.position.x for m in maps_list)
    min_y = min(m.info.origin.position.y for m in maps_list)
    max_x = max(m.info.origin.position.x + (m.info.width * m.info.resolution) 
                for m in maps_list)
    max_y = max(m.info.origin.position.y + (m.info.height * m.info.resolution) 
                for m in maps_list)
    
    # Create merged map
    merged_map = OccupancyGrid()
    merged_map.header = maps_list[0].header
    merged_map.header.frame_id = 'map'
    merged_map.info.origin.position.x = min_x
    merged_map.info.origin.position.y = min_y
    merged_map.info.resolution = min(m.info.resolution for m in maps_list)
    merged_map.info.width = int(np.ceil((max_x - min_x) / merged_map.info.resolution))
    merged_map.info.height = int(np.ceil((max_y - min_y) / merged_map.info.resolution))
    merged_map.data = [-1] * (merged_map.info.width * merged_map.info.height)
    
    # Merge all maps
    for map_msg in maps_list:
        for y in range(map_msg.info.height):
            for x in range(map_msg.info.width):
                i = x + y * map_msg.info.width
                merged_x = int(np.floor((map_msg.info.origin.position.x + x * map_msg.info.resolution - min_x) 
                                       / merged_map.info.resolution))
                merged_y = int(np.floor((map_msg.info.origin.position.y + y * map_msg.info.resolution - min_y) 
                                       / merged_map.info.resolution))
                merged_i = merged_x + merged_y * merged_map.info.width
                
                # Only update if current cell is unknown (-1) or if the new value is occupied (100)
                if merged_map.data[merged_i] == -1 or map_msg.data[i] == 100:
                    merged_map.data[merged_i] = map_msg.data[i]
    
    return merged_map


class MergeMapNode(Node):
    def __init__(self):
        super().__init__('merge_map_node')
        
        # Declare parameters with defaults
        self.declare_parameter('num_robots', 2)
        self.declare_parameter('topic_prefix', 'robot')
        self.declare_parameter('publish_frequency', 1.0)  # Hz
        
        # Get parameters
        self.num_robots = self.get_parameter('num_robots').value
        self.topic_prefix = self.get_parameter('topic_prefix').value
        publish_frequency = self.get_parameter('publish_frequency').value
        
        self.get_logger().info(f'Initializing merge_map_node for {self.num_robots} robots')
        self.get_logger().info(f'Topic prefix: {self.topic_prefix}')
        
        # Create publisher
        self.publisher = self.create_publisher(OccupancyGrid, '/map', 10)
        
        # Create dictionary to store maps from all robots
        self.maps = {}
        
        # Create subscriptions for each robot
        self.map_subscriptions = []
        for i in range(self.num_robots):
            topic_name = f'/{self.topic_prefix}{i+1}/map'
            self.get_logger().info(f'Subscribing to: {topic_name}')
            
            # Create a lambda with default argument to capture current i value
            sub = self.create_subscription(
                OccupancyGrid, 
                topic_name,
                lambda msg, robot_idx=i: self.map_callback(msg, robot_idx),
                10
            )
            self.map_subscriptions.append(sub)
            self.maps[i] = None
        
        # Create timer for periodic merging and publishing
        timer_period = 1.0 / publish_frequency
        self.timer = self.create_timer(timer_period, self.merge_and_publish)
        
    def map_callback(self, msg, robot_idx):
        """Callback function for receiving map from a robot"""
        self.maps[robot_idx] = msg
        self.get_logger().debug(f'Received map from robot {robot_idx}')
    
    def merge_and_publish(self):
        """Merge available maps and publish the result"""
        # Get list of available maps (filter out None values)
        available_maps = [self.maps[i] for i in range(self.num_robots) if self.maps[i] is not None]
        
        # Only publish if we have at least one map
        if available_maps:
            merged_map = merge_maps(available_maps)
            if merged_map:
                self.publisher.publish(merged_map)
                self.get_logger().debug(f'Published merged map from {len(available_maps)} robots')




def main(args=None):
    """
    Run the merge_map_node.
    
    Parameters can be passed via command line:
    - num_robots: Number of robots to merge maps from (default: 2)
    - topic_prefix: Prefix for robot topic names (default: 'robot')
    - publish_frequency: Frequency of map merging in Hz (default: 1.0)
    
    Examples:
        # For 3 robots with prefix 'robot':
        ros2 run merge_map merge_map --ros-args -p num_robots:=3
        
        # For 4 robots with custom prefix:
        ros2 run merge_map merge_map --ros-args -p num_robots:=4 -p topic_prefix:=my_robot
        
        # With custom publish frequency (10 Hz):
        ros2 run merge_map merge_map --ros-args -p num_robots:=3 -p publish_frequency:=10.0
    """
    rclpy.init(args=args)
    merge_map_node = MergeMapNode()
    try:
        rclpy.spin(merge_map_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        merge_map_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
