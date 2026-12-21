import os

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg = get_package_share_directory("go2_bringup")

    nav_nodes = []

    for ns in ["robot1", "robot2"]:

        params_file = os.path.join(
            pkg,
            "config",
            f"nav2_params_{ns}.yaml"
        )

        common_params = [
            params_file,
            {"use_sim_time": True},
        ]

        # IMPORTANT:
        # Do not remap /tf or /tf_static.
        # Both robots use the shared TF topics with unique frame IDs.

        managed_nodes = [
            "controller_server",
            "smoother_server",
            "planner_server",
            "behavior_server",
            "collision_monitor",
            "bt_navigator",
        ]

        nav_nodes.extend([

            Node(
                package="nav2_controller",
                executable="controller_server",
                namespace=ns,
                name="controller_server",
                output="screen",
                parameters=common_params,
                remappings=[("cmd_vel", "cmd_vel_nav")],
            ),

            Node(
                package="nav2_smoother",
                executable="smoother_server",
                namespace=ns,
                name="smoother_server",
                output="screen",
                parameters=common_params,
            ),

            Node(
                package="nav2_planner",
                executable="planner_server",
                namespace=ns,
                name="planner_server",
                output="screen",
                parameters=common_params,
            ),

            Node(
                package="nav2_behaviors",
                executable="behavior_server",
                namespace=ns,
                name="behavior_server",
                output="screen",
                parameters=common_params,
                remappings=[("cmd_vel", "cmd_vel_nav")],
            ),

            Node(
                package="nav2_collision_monitor",
                executable="collision_monitor",
                namespace=ns,
                name="collision_monitor",
                output="screen",
                parameters=common_params,
            ),

            Node(
                package="nav2_bt_navigator",
                executable="bt_navigator",
                namespace=ns,
                name="bt_navigator",
                output="screen",
                parameters=common_params,
            ),

            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                namespace=ns,
                name="lifecycle_manager_navigation",
                output="screen",
                parameters=[{
                    "use_sim_time": True,
                    "autostart": True,
                    "node_names": managed_nodes,
                }],
            ),

        ])

    return LaunchDescription(nav_nodes)