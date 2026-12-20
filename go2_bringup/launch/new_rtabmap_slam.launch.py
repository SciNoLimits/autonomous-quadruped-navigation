"""
RTAB-Map Hybrid Camera + LiDAR 3D Graph SLAM for Unitree Go2.

Architecture:
    RGB camera       -> /camera/image_raw
    Depth camera     -> /camera/depth/image_raw
    Camera info      -> /camera/camera_info
    4D LiDAR         -> /utlidar/cloud_filtered
    Fused odometry   -> /odom

Pipeline:
    RGB + Depth + CameraInfo -> rgbd_sync -> /rgbd_image
    /rgbd_image + 3D LiDAR (/utlidar/cloud_filtered) + /odom -> RTAB-Map

Outputs:
    /map                  (2D occupancy grid for Nav2 / frontier exploration)
    /rtabmap/cloud_map    (Fused 3D RGB-colored point cloud: dense camera + 360 LiDAR)
    /rtabmap/mapGraph     (Pose graph nodes + odometry/loop-closure links)
    /rtabmap/mapData      (Full graph data)
    map -> odom TF        (Localization transform)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("go2_bringup")

    headless = LaunchConfiguration("headless")
    with_sim = LaunchConfiguration("with_sim")
    localization = LaunchConfiguration("localization")
    continue_map = LaunchConfiguration("continue_map")

    # ---------------------------------------------------------
    # SIMULATION (Go2 + CHAMP + Sensors + EKF Odom)
    # ---------------------------------------------------------
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg, "launch", "go2_champ.launch.py")
        ),
        launch_arguments={
            "headless": headless,
            "champ": "true",
            "world": LaunchConfiguration("world"),
            "spawn_x": LaunchConfiguration("spawn_x"),
            "spawn_y": LaunchConfiguration("spawn_y"),
            "spawn_yaw": LaunchConfiguration("spawn_yaw"),
        }.items(),
        condition=IfCondition(with_sim),
    )

    # ---------------------------------------------------------
    # LIDAR SELF FILTER (Strip Go2 body/legs from L1 cloud)
    # ---------------------------------------------------------
    self_filter = Node(
        package="go2_exploration",
        executable="self_filter",
        name="self_filter",
        output="screen",
        parameters=[{"use_sim_time": True}],
    )

    # ---------------------------------------------------------
    # POINTCLOUD TO LASERSCAN (2D /scan for Nav2 local costmap)
    # ---------------------------------------------------------
    p2l = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        output="screen",
        remappings=[
            ("cloud_in", "/utlidar/cloud_filtered"),
            ("scan", "/scan"),
        ],
        parameters=[
            os.path.join(pkg, "config", "pointcloud_to_laserscan.yaml"),
            {"use_sim_time": True},
        ],
    )


    # ---------------------------------------------------------
    # RGB-D SYNCHRONIZATION (Native RGB + Native Depth Camera)
    # ---------------------------------------------------------
    rgbd_sync = Node(
        package="rtabmap_sync",
        executable="rgbd_sync",
        name="rgbd_sync",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "approx_sync": True,
                "approx_sync_max_interval": 0.05,
                "topic_queue_size": 30,
                "sync_queue_size": 30,
                "qos": 1,
                "qos_camera_info": 1,
            }
        ],
        remappings=[
            ("rgb/image", "/camera/image_raw"),
            ("depth/image", "/camera/depth/image_raw"),
            ("rgb/camera_info", "/camera/camera_info"),
            ("rgbd_image", "/rgbd_image"),
        ],
    )

    # ---------------------------------------------------------
    # RTAB-MAP PARAMETERS (Hybrid RGB-D + 3D LiDAR SLAM)
    # ---------------------------------------------------------
    rtabmap_params = {
        "use_sim_time": True,
        "frame_id": "base_link",
        "map_frame_id": "map",

        # --- Inputs: Synced RGB-D Image + 3D LiDAR Cloud ---
        "subscribe_rgb": False,
        "subscribe_depth": False,
        "subscribe_rgbd": True,
        "subscribe_scan_cloud": True,

        # --- Synchronization ---
        "approx_sync": True,
        "approx_sync_max_interval": 0.1,
        "sync_queue_size": 30,
        "odom_sensor_sync": False,
        "wait_for_transform": 2.0,
        "qos_image": 1,
        "qos_camera_info": 1,
        "qos_scan": 1,
        "qos_odom": 1,

        # --- Registration: Pure 3D LiDAR ICP + Ground Lock ---
        "Reg/Strategy": "1",                 # 1 = ICP (uses 3D LiDAR for drift-free pose)
        "Reg/Force3DoF": "true",             # Ground robot: lock z, roll, pitch
        "Icp/VoxelSize": "0.05",
        "Icp/PointToPlane": "true",
        "Icp/MaxCorrespondenceDistance": "0.3",
        "Icp/Epsilon": "0.001",

        # --- Loop Closure: Geometric Proximity Only (Safe in repetitive warehouses) ---
        "Kp/MaxFeatures": "-1",              # Disable visual BoW loop closures to avoid false matches
        "RGBD/ProximityBySpace": "true",     # LiDAR-geometry loop closure
        "RGBD/ProximityPathMaxNeighbors": "10",
        "RGBD/NeighborLinkRefining": "true",
        "RGBD/AngularUpdate": "0.05",
        "RGBD/LinearUpdate": "0.05",

        # --- Hybrid 3D Colored Map + 2D Grid Assembly ---
        "RGBD/CreateOccupancyGrid": "true",
        "Grid/Sensor": "1",                  # 2 = Fuse BOTH RGB-D camera (1) AND 3D LiDAR (0)
        "Grid/FromDepth": "true",            # Dense colored 3D points from RGB-D + 360 LiDAR walls
        "Grid/3D": "true",                   # Publish full 3D colored map on /rtabmap/cloud_map
        "Grid/RayTracing": "false",          # Keep false so 3D RGB colors are not overwritten
        "Grid/NormalsSegmentation": "false",
        "Grid/CellSize": "0.02",             # 2 cm resolution
        "Grid/RangeMax": "4.0",
        "Grid/RangeMin": "0.4",
        "Grid/DepthDecimation": "1", 
        "Grid/MaxGroundHeight": "0.10",
        "Grid/MaxObstacleHeight": "1.8",
        "map_always_update": True,
        "map_empty_ray_tracing": False,

        # --- Optimization & Memory (Orin-friendly) ---
        "RGBD/OptimizeMaxError": "3.0",
        "Mem/STMSize": "30",
        "Rtabmap/DetectionRate": "2.0",
        "cloud_output_voxelized": True,
    }

    rtabmap_remap = [
        ("scan_cloud", "/utlidar/cloud_filtered"),
        ("odom", "/odom"),
        ("rgbd_image", "/rgbd_image"),
        ("map", LaunchConfiguration("grid_topic")),
    ]

    # ---------------------------------------------------------
    # OPERATIONAL MODES (Fresh Mapping / Continue / Localize)
    # ---------------------------------------------------------
    map_params = dict(rtabmap_params)
    map_params["Mem/IncrementalMemory"] = "true"

    loc_params = dict(rtabmap_params)
    loc_params["Mem/IncrementalMemory"] = "false"
    loc_params["Mem/InitWMWithAllNodes"] = "true"
    loc_params["RGBD/StartAtOrigin"] = "true"

    cont_params = dict(map_params)
    cont_params["Mem/InitWMWithAllNodes"] = "true"

    fresh_cond = IfCondition(
        PythonExpression([
            "'", localization, "' == 'false' and '", continue_map, "' == 'false'"
        ])
    )

    rtabmap_map = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        name="rtabmap",
        namespace="rtabmap",
        output="screen",
        parameters=[map_params],
        remappings=rtabmap_remap,
        arguments=["-d"],
        condition=fresh_cond,
    )

    rtabmap_cont = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        name="rtabmap",
        namespace="rtabmap",
        output="screen",
        parameters=[cont_params],
        remappings=rtabmap_remap,
        arguments=[],
        condition=IfCondition(continue_map),
    )

    rtabmap_loc = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        name="rtabmap",
        namespace="rtabmap",
        output="screen",
        parameters=[loc_params],
        remappings=rtabmap_remap,
        condition=IfCondition(localization),
    )

    # ---------------------------------------------------------
    # LAUNCH DESCRIPTION
    # ---------------------------------------------------------
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("with_sim", default_value="true"),
        DeclareLaunchArgument("world", default_value="warehouse.sdf"),
        DeclareLaunchArgument("localization", default_value="false"),
        DeclareLaunchArgument("continue_map", default_value="false"),
        DeclareLaunchArgument("grid_topic", default_value="/map"),
        DeclareLaunchArgument("spawn_x", default_value="0.0"),
        DeclareLaunchArgument("spawn_y", default_value="0.0"),
        DeclareLaunchArgument("spawn_yaw", default_value="0.0"),

        sim,
        self_filter,
        p2l,

        # Start RGB-D sync once camera bridges are active
        TimerAction(
            period=10.0,
            actions=[rgbd_sync],
        ),

        # Start RTAB-Map after sensors and EKF odometry stabilize
        TimerAction(
            period=14.0,
            actions=[
                rtabmap_map,
                rtabmap_cont,
                rtabmap_loc,
            ],
        ),
    ])
