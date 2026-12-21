# RViz2 launch file for multi-robot setup.
# Launches one RViz2 instance for a single robot namespace.
# Usage:
#   ros2 launch multi_robot rviz_launch.py namespace:=tb1

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import ReplaceString


def generate_launch_description():
    multi_robot_pkg = get_package_share_directory('multi_robot')
    rviz_config_file = os.path.join(multi_robot_pkg, 'rviz', 'nav2_default_view.rviz')

    namespace = LaunchConfiguration('namespace')

    namespaced_config = ReplaceString(
        source_file=rviz_config_file,
        replacements={'<robot_namespace>': namespace})

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace',
            default_value='tb1',
            description='Robot namespace to launch RViz for (e.g. tb1, tb2, tb3)'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true'),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            namespace=namespace,
            output='screen',
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            arguments=['-d', namespaced_config],
            remappings=[
                ('/tf', 'tf'),
                ('/tf_static', 'tf_static'),
                ('/map', 'map'),
                ('/goal_pose', 'goal_pose'),
                ('/clicked_point', 'clicked_point'),
                ('/initialpose', 'initialpose'),
            ]
        ),
    ])
