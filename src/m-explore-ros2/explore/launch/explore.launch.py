import os

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    ld = LaunchDescription()
    config = os.path.join(
        get_package_share_directory("explore_lite"), "config", "params.yaml"
    )
    use_sim_time = LaunchConfiguration("use_sim_time")
    robot_namespace = LaunchConfiguration("robot_namespace")

    declare_use_sim_time_argument = DeclareLaunchArgument(
        "use_sim_time", default_value="true", description="Use simulation/Gazebo clock"
    )
    declare_namespace_argument = DeclareLaunchArgument(
        "robot_namespace",
        default_value="",
        description="Namespace for the explore node (e.g., robot0, tb3_0)",
    )

    # Create node with parameters
    node = Node(
        package="explore_lite",
        name="explore_node",
        namespace=robot_namespace,
        executable="explore",
        parameters=[
            config,
            {
                "use_sim_time": use_sim_time,
                "costmap_topic": "map",
                "costmap_updates_topic": "map_updates",
            },
        ],
        output="screen",
    )
    ld.add_action(declare_use_sim_time_argument)
    ld.add_action(declare_namespace_argument)
    ld.add_action(node)
    return ld
