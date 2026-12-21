# Authors: Abdulkadir Ture
# Github : abdulkadrtr
# Enhanced for multi-robot map merging with configurable parameters

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    """
    Launch description for multi-robot map merger.
    
    Arguments:
        num_robots: Number of robots to merge maps from (default: 2)
        topic_prefix: Prefix for robot topic names (default: robot)
        publish_frequency: Frequency of map merging in Hz (default: 1.0)
        use_sim_time: Use simulation time (default: True)
        launch_rviz: Launch RViz2 (default: True)
    """
    
    # Declare launch arguments
    num_robots_arg = DeclareLaunchArgument(
        'num_robots',
        default_value='2',
        description='Number of robots to merge maps from'
    )
    
    topic_prefix_arg = DeclareLaunchArgument(
        'topic_prefix',
        default_value='tb',
        description='Prefix for robot topic names (e.g., robot, tb3, husky)'
    )
    
    publish_frequency_arg = DeclareLaunchArgument(
        'publish_frequency',
        default_value='1.0',
        description='Frequency of map merging in Hz'
    )
    
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='True',
        description='Use simulation time'
    )
    
    launch_rviz_arg = DeclareLaunchArgument(
        'launch_rviz',
        default_value='True',
        description='Launch RViz2 visualization'
    )
    
    # Get launch configurations
    num_robots = LaunchConfiguration('num_robots')
    topic_prefix = LaunchConfiguration('topic_prefix')
    publish_frequency = LaunchConfiguration('publish_frequency')
    use_sim_time = LaunchConfiguration('use_sim_time')
    launch_rviz = LaunchConfiguration('launch_rviz')
    
    # Path to RViz config
    rviz_file = os.path.join(
        get_package_share_directory('merge_map'), 
        'config', 
        'merge_map.rviz'
    )
    
    # RViz2 node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(launch_rviz)
    )
    
    # Merge map node
    merge_map_node = Node(
        package='merge_map',
        executable='merge_map',
        name='merge_map_node',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'num_robots': num_robots},
            {'topic_prefix': topic_prefix},
            {'publish_frequency': publish_frequency},
        ],
    )
    
    return LaunchDescription([
        num_robots_arg,
        topic_prefix_arg,
        publish_frequency_arg,
        use_sim_time_arg,
        launch_rviz_arg,
        # rviz_node,
        merge_map_node,
    ])
