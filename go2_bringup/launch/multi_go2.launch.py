import os
import subprocess

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace


def setup_multi_go2(context):

    # --------------------------------------------------
    # 1. Package paths and launch arguments
    # --------------------------------------------------

    desc = get_package_share_directory("go2_description")
    worlds = get_package_share_directory("go2_worlds")
    bringup = get_package_share_directory("go2_bringup")
    
    multi_controller_config = os.path.join(
        bringup, "config", "ros_control_multi.yaml"
    )

    gz_control_prefix = get_package_prefix("gz_ros2_control")

    world = LaunchConfiguration("world").perform(context)
    headless = LaunchConfiguration("headless").perform(context).lower()

    world_path = os.path.join(worlds, "worlds", world)
    xacro_file = os.path.join(desc, "xacro", "robot_gz.xacro")

    champ_bringup = get_package_share_directory("champ_bringup")
    go2_config = get_package_share_directory("go2_config")
    
    champ_launch = os.path.join(
        bringup, "launch", "champ_multi.launch.py"
    )

    # --------------------------------------------------
    # 2. Generate separate robot descriptions
    # --------------------------------------------------

    robot_descriptions = {}

    for ns in ["robot1", "robot2"]:

        result = subprocess.run(
            [
                "xacro",
                xacro_file,
                f"robot_namespace:={ns}",
                f"controller_config:={multi_controller_config}",
            ],
            capture_output=True,
            text=True,
            check=True,
        )

        urdf_path = f"/tmp/go2_{ns}.urdf"

        with open(urdf_path, "w") as urdf_file:
            urdf_file.write(result.stdout)

        robot_descriptions[ns] = result.stdout

    # --------------------------------------------------
    # 3. Gazebo environment
    # --------------------------------------------------

    env = os.environ.copy()

    resource_paths = [
        os.path.join(worlds, "models"),
        os.path.join(worlds, "worlds"),
        os.path.join(desc, "meshes"),
    ]

    if env.get("GZ_SIM_RESOURCE_PATH"):
        resource_paths.append(env["GZ_SIM_RESOURCE_PATH"])

    env["GZ_SIM_RESOURCE_PATH"] = ":".join(resource_paths)

    plugin_paths = [
        os.path.join(gz_control_prefix, "lib"),
    ]

    if env.get("GZ_SIM_SYSTEM_PLUGIN_PATH"):
        plugin_paths.append(env["GZ_SIM_SYSTEM_PLUGIN_PATH"])

    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = ":".join(plugin_paths)

    gz_flags = ["-r"]

    if headless in ("true", "1", "yes"):
        gz_flags.append("-s")

    # --------------------------------------------------
    # 4. Start ONE Gazebo instance
    # --------------------------------------------------

    gazebo = ExecuteProcess(
        cmd=["gz", "sim", *gz_flags, world_path],
        output="screen",
        additional_env=env,
    )

    # --------------------------------------------------
    # 5. Shared Gazebo clock bridge
    # --------------------------------------------------

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="clock_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
        ],
        output="screen",
    )

    # --------------------------------------------------
    # Multi-robot sensor bridges
    # --------------------------------------------------

    sensor_bridge_config = os.path.join(
        bringup, "config", "ros_gz_bridge_multi.yaml"
    )

    sensor_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="multi_robot_sensor_bridge",
        parameters=[
            {"config_file": sensor_bridge_config}
        ],
        output="screen",
    )

    # --------------------------------------------------
    # Independent LiDAR self-filters
    # --------------------------------------------------

    self_filter_nodes = []

    for ns in ["robot1", "robot2"]:

        self_filter = Node(
            package="go2_exploration",
            executable="self_filter",
            namespace=ns,
            name="self_filter",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "base_frame": f"{ns}/base_link",
                "input_topic": f"/{ns}/utlidar/points",
                "output_topic": f"/{ns}/utlidar/cloud_filtered",
            }],
        )

        self_filter_nodes.append(self_filter)
        

    p2l_nodes = []
    
    for ns in ["robot1", "robot2"]:
        p2l = Node(
            package="pointcloud_to_laserscan",
            executable="pointcloud_to_laserscan_node",
            namespace=ns,
            name="pointcloud_to_laserscan",
            output="screen",
            remappings=[
                ("cloud_in", f"/{ns}/utlidar/cloud_filtered"),
                ("scan", f"/{ns}/scan"),
            ],
            parameters=[
                os.path.join(bringup, "config", "pointcloud_to_laserscan.yaml"),
                {
                    "use_sim_time": True,
                    "target_frame": f"{ns}/base_link",
                },
            ],
        )
        p2l_nodes.append(p2l)

    # --------------------------------------------------
    # 6. Robot state publishers
    # --------------------------------------------------

    rsp_nodes = []

    for ns in ["robot1", "robot2"]:

        rsp = Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=ns,
            name="robot_state_publisher",
            output="screen",
            parameters=[
                {
                    "robot_description": robot_descriptions[ns],
                    "use_sim_time": True,
                    "frame_prefix": f"{ns}/",
                }
            ],
            remappings=[
                    ("tf", "/tf"),
                    ("tf_static", "/tf_static"),
                ],
        )

        rsp_nodes.append(rsp)

    # --------------------------------------------------
    # CHAMP: independent control and state estimation
    # --------------------------------------------------

    champ_nodes = []

    for ns in ["robot1", "robot2"]:

        champ = GroupAction(
            actions=[
                PushRosNamespace(ns),

                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(champ_launch),

                    launch_arguments={
                        "description_path": f"/tmp/go2_{ns}.urdf",

                        "joints_map_path": os.path.join(
                            go2_config, "config", "joints", "joints.yaml"
                        ),

                        "links_map_path": os.path.join(
                            go2_config, "config", "links", "links.yaml"
                        ),

                        "gait_config_path": os.path.join(
                            go2_config, "config", "gait", "gait.yaml"
                        ),

                        "use_sim_time": "true",
                        "robot_name": ns,
                        "base_link_frame": f"{ns}/base_link",

                        "gazebo": "true",
                        "lite": "false",
                        "rviz": "false",

                        "orientation_from_imu": "true",

                        "joint_controller_topic":
                            "joint_group_effort_controller/joint_trajectory",

                        "joint_hardware_connected": "false",
                        "publish_joint_control": "true",
                        "publish_joint_states": "false",
                        "publish_foot_contacts": "true",
                        "publish_odom_tf": "false",
                        "close_loop_odom": "true",

                    }.items(),
                ),
            ]
        )

        champ_nodes.append(champ)

    # --------------------------------------------------
    # 7. Spawn both robots
    # --------------------------------------------------

    spawn1 = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic", "/robot1/robot_description",
            "-name", "go2_1",
            "-x", "-8.0",
            "-y", "-1.5",
            "-z", "0.30",
            "-Y", "0.0",
        ],
    )

    spawn2 = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic", "/robot2/robot_description",
            "-name", "go2_2",
            "-x", "-8.0",
            "-y", "1.5",
            "-z", "0.30",
            "-Y", "0.0",
        ],
    )

    # --------------------------------------------------
    # 8. Controller spawners
    # --------------------------------------------------

    def controller_spawner(ns, controller):

        return Node(
                package="controller_manager",
                executable="spawner",
                namespace=ns,
                arguments=[
                    controller,
                    "-c",
                    f"/{ns}/controller_manager",
                    "--param-file",
                    multi_controller_config,
                ],
                output="screen",
            )

    jsb1 = controller_spawner(
        "robot1", "joint_states_controller"
    )

    jtc1 = controller_spawner(
        "robot1", "joint_group_effort_controller"
    )

    jsb2 = controller_spawner(
        "robot2", "joint_states_controller"
    )

    jtc2 = controller_spawner(
        "robot2", "joint_group_effort_controller"
    )

    # Start trajectory controller after joint-state broadcaster
    def start_next_on_success(next_action):
        def callback(event, context):
            if event.returncode == 0:
                return [next_action]
    
            print(
                f"Previous process failed (exit code {event.returncode}). "
                "Skipping dependent controller startup."
            )
            return []
    
        return callback
    
    
    controller_events = [
    
        # Robot 1: spawn -> joint state broadcaster -> trajectory controller
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn1,
                on_exit=start_next_on_success(jsb1),
            )
        ),
    
        RegisterEventHandler(
            OnProcessExit(
                target_action=jsb1,
                on_exit=start_next_on_success(jtc1),
            )
        ),
    
        # Robot 2: spawn -> joint state broadcaster -> trajectory controller
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn2,
                on_exit=start_next_on_success(jsb2),
            )
        ),
    
        RegisterEventHandler(
            OnProcessExit(
                target_action=jsb2,
                on_exit=start_next_on_success(jtc2),
            )
        ),

        # Start each CHAMP instance only after its trajectory controller is active.
        RegisterEventHandler(
            OnProcessExit(
                target_action=jtc1,
                on_exit=start_next_on_success(champ_nodes[0]),
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=jtc2,
                on_exit=start_next_on_success(champ_nodes[1]),
            )
        ),
    ]


    # --------------------------------------------------
    # 9. Return launch actions
    # --------------------------------------------------

    return [
        gazebo,
        clock_bridge,
        sensor_bridge,
        
        *rsp_nodes,
        *self_filter_nodes,
        *p2l_nodes,
        *controller_events,

        # Give Gazebo time to start before spawning.
        TimerAction(
            period=8.0,
            actions=[
                spawn1,
                spawn2,
            ],
        ),
    ]


def generate_launch_description():

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value="warehouse.sdf",
            ),

            DeclareLaunchArgument(
                "headless",
                default_value="false",
            ),

            OpaqueFunction(
                function=setup_multi_go2,
            ),
        ]
    )