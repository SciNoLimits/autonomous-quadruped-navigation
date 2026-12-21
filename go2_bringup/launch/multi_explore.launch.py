from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    explorer_nodes = []

    for ns in ["robot1", "robot2"]:
        explorer = Node(
            package="go2_exploration",
            executable="frontier_explorer",
            namespace=ns,
            name="frontier_explorer",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "autostart": False,

                "robot_base_frame": f"{ns}/base_link",
                "map_frame": f"{ns}/map",
                "map_topic": "map",

                "frontier_marker_topic": "explore/frontiers",
                "start_service": "explore/start",
                "stop_service": "explore/stop",
            }],
        )

        explorer_nodes.append(explorer)

    return LaunchDescription(explorer_nodes)