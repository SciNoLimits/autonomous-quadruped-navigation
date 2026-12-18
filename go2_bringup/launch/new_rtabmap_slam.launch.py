"""
RTAB-Map graph SLAM for Unitree Go2.

Architecture:
    RGB camera       -> /camera/image_raw
    Camera info      -> /camera/camera_info
    4D LiDAR         -> /utlidar/cloud_filtered
    Fused odometry   -> /odom

Pipeline:
    LiDAR -> pointcloud_to_depthimage -> /lidar_depth/image_raw
    RGB + depth -> rgbd_sync -> /rgbd_image
    RGBD + LiDAR cloud + odometry -> RTAB-Map

Outputs:
    /map
    /rtabmap/cloud_map
    /rtabmap/mapGraph
    /rtabmap/mapData
    map -> odom TF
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
from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)
from launch.substitutions import (
    LaunchConfiguration,
    PythonExpression,
)
from launch_ros.actions import Node


def generate_launch_description():

    pkg = get_package_share_directory("go2_bringup")

    headless = LaunchConfiguration("headless")
    with_sim = LaunchConfiguration("with_sim")
    localization = LaunchConfiguration("localization")
    continue_map = LaunchConfiguration("continue_map")

    # ---------------------------------------------------------
    # SIMULATION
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
    # LIDAR SELF FILTER
    # ---------------------------------------------------------

    self_filter = Node(
        package="go2_exploration",
        executable="self_filter",
        name="self_filter",
        output="screen",
        parameters=[
            {"use_sim_time": True}
        ],
    )

    # ---------------------------------------------------------
    # POINTCLOUD TO LASERSCAN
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
            os.path.join(
                pkg,
                "config",
                "pointcloud_to_laserscan.yaml"
            ),
            {"use_sim_time": True},
        ],
    )

    # ---------------------------------------------------------
    # LIDAR TO CAMERA DEPTH IMAGE
    # ---------------------------------------------------------

    lidar_to_depth = Node(
        package="rtabmap_util",
        executable="pointcloud_to_depthimage",
        name="lidar_to_depthimage",
        output="screen",

        parameters=[
            {
                "use_sim_time": True,

                "fixed_frame_id": "odom",

                "approx": True,

                "decimation": 4,

                "fill_holes_size": 0,

                "wait_for_transform": 1.0,

                "qos": 1,
                "qos_camera_info": 1,
            }
        ],

        remappings=[
            ("cloud", "/utlidar/cloud_filtered"),
            ("camera_info", "/camera/camera_info"),
            ("image_raw", "/lidar_depth/image_raw"),
        ],
    )

    # ---------------------------------------------------------
    # RGBD SYNCHRONIZATION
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

            ("depth/image", "/lidar_depth/image_raw"),

            ("rgb/camera_info", "/camera/camera_info"),

            ("rgbd_image", "/rgbd_image"),
        ],
    )

    # ---------------------------------------------------------
    # RTAB-MAP PARAMETERS
    # ---------------------------------------------------------

    rtabmap_params = {

        "use_sim_time": True,

        "frame_id": "base_link",

        "map_frame_id": "map",

        # INPUTS
        "subscribe_rgb": False,

        "subscribe_depth": False,

        "subscribe_rgbd": True,

        "subscribe_scan_cloud": True,

        # SYNCHRONIZATION
        "approx_sync": True,

        "approx_sync_max_interval": 0.05,

        "sync_queue_size": 30,

        "odom_sensor_sync": True,

        "wait_for_transform": 2.0,

        "qos_image": 1,

        "qos_camera_info": 1,

        "qos_scan": 1,

        "qos_odom": 1,

        # ICP REGISTRATION
        "Reg/Strategy": "1",

        "Reg/Force3DoF": "true",

        "Icp/VoxelSize": "0.05",

        "Icp/PointToPlane": "true",

        "Icp/MaxCorrespondenceDistance": "0.3",

        "Icp/Epsilon": "0.001",

        # VISUAL FEATURES
        "RGBD/Enabled": "true",

        "Vis/MinInliers": "15",

        "Vis/MaxFeatures": "500",

        # LOOP CLOSURE
        "RGBD/ProximityBySpace": "true",

        "RGBD/ProximityPathMaxNeighbors": "10",

        "RGBD/NeighborLinkRefining": "true",

        "RGBD/AngularUpdate": "0.05",

        "RGBD/LinearUpdate": "0.05",

        # OCCUPANCY GRID
        "RGBD/CreateOccupancyGrid": "true",

        "Grid/Sensor": "0",

        "Grid/FromDepth": "false",

        "Grid/3D": "true",

        "Grid/RayTracing": "true",

        "Grid/NormalsSegmentation": "false",

        "Grid/CellSize": "0.05",

        "Grid/RangeMax": "5.0",

        "Grid/MaxGroundHeight": "0.10",

        "Grid/MaxObstacleHeight": "1.8",

        # OPTIMIZATION
        "RGBD/OptimizeMaxError": "3.0",

        # MEMORY
        "Mem/STMSize": "30",

        "Rtabmap/DetectionRate": "2.0",

        "cloud_output_voxelized": True,
    }

    # ---------------------------------------------------------
    # TOPIC REMAPPING
    # ---------------------------------------------------------

    rtabmap_remap = [

        ("scan_cloud", "/utlidar/cloud_filtered"),

        ("odom", "/odom"),

        ("rgbd_image", "/rgbd_image"),

        ("map", LaunchConfiguration("grid_topic")),
    ]

    # ---------------------------------------------------------
    # MAPPING MODE
    # ---------------------------------------------------------

    map_params = dict(rtabmap_params)

    map_params["Mem/IncrementalMemory"] = "true"

    # ---------------------------------------------------------
    # LOCALIZATION MODE
    # ---------------------------------------------------------

    loc_params = dict(rtabmap_params)

    loc_params["Mem/IncrementalMemory"] = "false"

    loc_params["Mem/InitWMWithAllNodes"] = "true"

    loc_params["RGBD/StartAtOrigin"] = "true"

    # ---------------------------------------------------------
    # CONTINUE MAPPING MODE
    # ---------------------------------------------------------

    cont_params = dict(map_params)

    cont_params["Mem/InitWMWithAllNodes"] = "true"

    # ---------------------------------------------------------
    # CONDITIONAL STARTUP
    # ---------------------------------------------------------

    fresh_cond = IfCondition(
        PythonExpression([
            "'",
            localization,
            "' == 'false' and '",
            continue_map,
            "' == 'false'"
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

        DeclareLaunchArgument(
            "headless",
            default_value="false"
        ),

        DeclareLaunchArgument(
            "with_sim",
            default_value="true"
        ),

        DeclareLaunchArgument(
            "world",
            default_value="warehouse.sdf"
        ),

        DeclareLaunchArgument(
            "localization",
            default_value="false"
        ),

        DeclareLaunchArgument(
            "continue_map",
            default_value="false"
        ),

        DeclareLaunchArgument(
            "grid_topic",
            default_value="/map"
        ),

        DeclareLaunchArgument(
            "spawn_x",
            default_value="0.0"
        ),

        DeclareLaunchArgument(
            "spawn_y",
            default_value="0.0"
        ),

        DeclareLaunchArgument(
            "spawn_yaw",
            default_value="0.0"
        ),

        sim,

        self_filter,

        p2l,

        # Start depth generation and RGBD synchronization.
        TimerAction(
            period=10.0,
            actions=[
                lidar_to_depth,
                rgbd_sync,
            ],
        ),

        # Start RTAB-Map after sensors and odometry are running.
        TimerAction(
            period=14.0,
            actions=[
                rtabmap_map,
                rtabmap_cont,
                rtabmap_loc,
            ],
        ),
    ])
