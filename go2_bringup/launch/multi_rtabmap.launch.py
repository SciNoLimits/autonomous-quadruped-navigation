import os

from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import Node


def generate_launch_description():

    slam_nodes = []

    for ns in ["robot1", "robot2"]:

        # --------------------------------------------------
        # RGB-D SYNCHRONIZATION
        # --------------------------------------------------

        rgbd_sync = Node(
            package="rtabmap_sync",
            executable="rgbd_sync",
            namespace=ns,
            name="rgbd_sync",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "approx_sync": True,
                "approx_sync_max_interval": 0.1,
                "topic_queue_size": 30,
                "sync_queue_size": 30,
                "qos": 1,
                "qos_camera_info": 1,
            }],
            remappings=[
                ("rgb/image", f"/{ns}/camera/image_raw"),
                ("depth/image", f"/{ns}/camera/depth/image_raw"),
                ("rgb/camera_info", f"/{ns}/camera/camera_info"),
                ("rgbd_image", f"/{ns}/rgbd_image"),
            ],
        )

        # --------------------------------------------------
        # RTAB-MAP PARAMETERS
        # --------------------------------------------------

        rtabmap_params = {
            "use_sim_time": True,

            "frame_id": f"{ns}/base_link",
            "odom_frame_id": f"{ns}/odom",
            "map_frame_id": f"{ns}/map",

            "subscribe_rgb": False,
            "subscribe_depth": False,
            "subscribe_rgbd": True,
            "subscribe_scan_cloud": True,

            "approx_sync": True,
            "approx_sync_max_interval": 0.1,
            "sync_queue_size": 30,
            "odom_sensor_sync": False,
            "wait_for_transform": 2.0,

            "qos_image": 1,
            "qos_camera_info": 1,
            "qos_scan": 1,
            "qos_odom": 1,

            # 3D LiDAR ICP registration
            "Reg/Strategy": "1",
            "Reg/Force3DoF": "true",
            "Icp/VoxelSize": "0.05",
            "Icp/PointToPlane": "true",
            "Icp/MaxCorrespondenceDistance": "0.3",
            "Icp/Epsilon": "0.001",

            # Geometric loop closure
            "RGBD/ProximityBySpace": "true",
            "RGBD/ProximityPathMaxNeighbors": "10",
            "RGBD/NeighborLinkRefining": "true",

            # 3D mapping
            "RGBD/CreateOccupancyGrid": "true",
            "Grid/Sensor": "2",
            "Grid/FromDepth": "true",
            "Grid/3D": "true",
            "Grid/NormalsSegmentation": "false",
            "Grid/CellSize": "0.05",
            "Grid/RangeMax": "8.0",
            "Grid/RangeMin": "0.4",
            "Grid/DepthDecimation": "1",
            "Grid/MaxGroundHeight": "0.10",
            "Grid/MaxObstacleHeight": "1.8",

            # Memory and mapping
            "Mem/IncrementalMemory": "true",
            "Mem/STMSize": "30",
            "Rtabmap/DetectionRate": "2.0",

            "publish_tf": True,
            "cloud_output_voxelized": True,
        }

        # Separate database for each robot
        database_path = os.path.expanduser(
            f"~/.ros/rtabmap_{ns}.db"
        )

        rtabmap = Node(
            package="rtabmap_slam",
            executable="rtabmap",
            namespace=f"{ns}/rtabmap",
            name="rtabmap",
            output="screen",
            parameters=[
                rtabmap_params,
                {"database_path": database_path},
            ],
            remappings=[
                ("rgbd_image", f"/{ns}/rgbd_image"),
                ("scan_cloud", f"/{ns}/utlidar/cloud_filtered"),
                ("odom", f"/{ns}/odom"),
                ("map", f"/{ns}/map"),
            ],
        )

        # Start synchronization before RTAB-Map
        slam_nodes.append(
            TimerAction(
                period=5.0,
                actions=[rgbd_sync],
            )
        )

        slam_nodes.append(
            TimerAction(
                period=10.0,
                actions=[rtabmap],
            )
        )

    return LaunchDescription(slam_nodes)