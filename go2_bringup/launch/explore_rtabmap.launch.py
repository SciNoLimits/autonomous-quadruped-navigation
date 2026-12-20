"""
Full Autonomous 3D RGB-D + LiDAR Mapping:
Gazebo Go2 + RTAB-Map 3D SLAM + Nav2 + Frontier Explorer.

Usage:
  ros2 launch go2_bringup explore_rtabmap.launch.py
  ros2 launch go2_bringup explore_rtabmap.launch.py world:=warehouse.sdf headless:=true
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("go2_bringup")

    headless = LaunchConfiguration("headless")
    world = LaunchConfiguration("world")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_yaw = LaunchConfiguration("spawn_yaw")

    # 1. Sim + Go2 + Sensors + RTAB-Map (starts at t=14s)
    rtabmap_slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, "launch", "new_rtabmap_slam.launch.py")
        ),
        launch_arguments={
            "headless": headless,
            "with_sim": "true",
            "world": world,
            "grid_topic": "/map",      # Publishes 2D /map for Nav2 & frontier_explorer
            "spawn_x": spawn_x,
            "spawn_y": spawn_y,
            "spawn_yaw": spawn_yaw,
        }.items(),
    )

    # 2. Nav2 Navigation Stack (starts at t=20s, after RTAB-Map publishes map->odom & /map)
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, "launch", "nav2.launch.py")
        ),
        launch_arguments={"use_sim_time": "true"}.items(),
    )

    # 3. Autonomous Frontier Explorer (starts at t=30s, after Nav2 lifecycle is active)
    frontier = Node(
        package="go2_exploration",
        executable="frontier_explorer",
        name="frontier_explorer",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "autostart": True,
                "robot_base_frame": "base_link",
            }
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("world", default_value="warehouse.sdf"),
        DeclareLaunchArgument("spawn_x", default_value="0.0"),
        DeclareLaunchArgument("spawn_y", default_value="0.0"),
        DeclareLaunchArgument("spawn_yaw", default_value="0.0"),

        rtabmap_slam,
        TimerAction(period=20.0, actions=[nav2]),
        TimerAction(period=30.0, actions=[frontier]),
    ])
