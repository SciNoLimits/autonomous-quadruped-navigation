#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    bringup_share = get_package_share_directory("go2_bringup")
    launch_dir = os.path.join(bringup_share, "launch")
    rviz_config = os.path.join(bringup_share, "rviz", "multi_go2.rviz")

    world = LaunchConfiguration("world")
    headless = LaunchConfiguration("headless")
    start_slam = LaunchConfiguration("start_slam")
    start_map_merge = LaunchConfiguration("start_map_merge")
    start_nav2 = LaunchConfiguration("start_nav2")
    start_rviz = LaunchConfiguration("start_rviz")
    start_exploration = LaunchConfiguration("start_exploration")

    def include(filename, launch_arguments=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(launch_dir, filename)
            ),
            launch_arguments=(launch_arguments or {}).items(),
        )

    # 1. Gazebo, both Go2 robots, bridges, CHAMP, EKF and scan generation.
    simulation = include(
        "multi_go2.launch.py",
        {
            "world": world,
            "headless": headless,
        },
    )

    # 2. Start both independent RGB-D + 3D LiDAR RTAB-Map pipelines.
    slam = TimerAction(
        period=15.0,
        actions=[
            include("multi_rtabmap.launch.py"),
        ],
        condition=IfCondition(start_slam),
    )

    # 3. Align each RTAB-Map frame into world and merge both 3D clouds.
    # These nodes wait for the required TF and cloud inputs to appear.
    map_alignment = Node(
        package="go2_map_merge",
        executable="map_alignment",
        name="map_alignment",
        output="screen",
        parameters=[{"use_sim_time": True, "world_frame": "world"}],
        condition=IfCondition(start_map_merge),
    )

    cloud_merger = Node(
        package="go2_map_merge",
        executable="cloud_merger",
        name="cloud_merger",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "world_frame": "world",
            "robot1_topic": "/robot1/rtabmap/cloud_map",
            "robot2_topic": "/robot2/rtabmap/cloud_map",
            "output_topic": "/shared_cloud_map",
            "voxel_size": 0.08,
            "publish_rate": 1.0,
        }],
        condition=IfCondition(start_map_merge),
    )

    map_merge_group = TimerAction(
        period=30.0,
        actions=[map_alignment, cloud_merger],
    )

    # 4. Start independent Nav2 stacks after SLAM has had time to initialise.
    navigation = TimerAction(
        period=40.0,
        actions=[include("multi_nav2.launch.py")],
        condition=IfCondition(start_nav2),
    )

    # 5. Open RViz with both maps, scans, robot models, frontiers and merged cloud.
    rviz = TimerAction(
        period=60.0,
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                name="multi_robot_rviz",
                output="screen",
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": True}],
            )
        ],
        condition=IfCondition(start_rviz),
    )

    # 6. Start both frontier explorers automatically.
    # This deliberately occurs after Nav2 startup, but the delay is not a
    # lifecycle readiness guarantee. Verify both Nav2 stacks are active.
    explorers = []
    for ns in ("robot1", "robot2"):
        explorers.append(
            Node(
                package="go2_exploration",
                executable="frontier_explorer",
                namespace=ns,
                name="frontier_explorer",
                output="screen",
                parameters=[{
                    "use_sim_time": True,
                    "autostart": True,
                    "robot_base_frame": f"{ns}/base_link",
                    "map_frame": f"{ns}/map",
                    "map_topic": "map",
                    "frontier_marker_topic": "explore/frontiers",
                    "start_service": "explore/start",
                    "stop_service": "explore/stop",
                }],
            )
        )

    exploration = TimerAction(
        period=75.0,
        actions=explorers,
        condition=IfCondition(start_exploration),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value="warehouse.sdf",
            description="Gazebo world filename inside go2_worlds/worlds",
        ),
        DeclareLaunchArgument(
            "headless",
            default_value="false",
            description="Run Gazebo without its GUI when true",
        ),
        DeclareLaunchArgument(
            "start_slam",
            default_value="true",
            description="Start independent RTAB-Map SLAM for both robots",
        ),
        DeclareLaunchArgument(
            "start_map_merge",
            default_value="true",
            description="Start world-frame alignment and shared 3D cloud merger",
        ),
        DeclareLaunchArgument(
            "start_nav2",
            default_value="true",
            description="Start both independent Nav2 stacks",
        ),
        DeclareLaunchArgument(
            "start_rviz",
            default_value="true",
            description="Open RViz with the supplied multi-robot configuration",
        ),
        DeclareLaunchArgument(
            "start_exploration",
            default_value="true",
            description="Automatically start both frontier explorers",
        ),

        simulation,
        slam,
        map_merge_group,
        navigation,
        rviz,
        exploration,
    ])
