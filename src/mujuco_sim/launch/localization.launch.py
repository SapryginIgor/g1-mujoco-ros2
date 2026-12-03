"""3D localization in the MuJoCo sim against a saved FAST-LIO map.

Starts FAST-LIO (odometry), global_localization (ICP against the saved map ->
TF map -> camera_init) and RViz with localization.rviz. With start_sim:=true it
also starts MuJoCo + g1_ctrl + bridge (g1_nav_sim.launch.py).

Recommended: start FAST-LIO only once the robot stands. A MuJoCo reset teleports the
robot, and FAST-LIO diverges if it is already running.
    terminal 1: ros2 launch mujuco_sim g1_nav_sim.launch.py   # stand up, reset, then:
    terminal 2: ros2 launch mujuco_sim localization.launch.py

    ros2 launch mujuco_sim localization.launch.py start_sim:=true   # all in one, FAST-LIO after 8 s
    ros2 launch mujuco_sim localization.launch.py map_path:=/abs/path/other_map.pcd
    ros2 launch mujuco_sim localization.launch.py initial_pose:="[2.0, -1.0, 1.57]"
    ros2 launch mujuco_sim localization.launch.py wait_for_initial_pose:=true   # click 2D Pose Estimate

See LOCALIZATION.md at the workspace root.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

WS = os.path.expanduser("~/g1-mujoco-ros2-nav-sim-G1-MuJoCo-ROS2-")
WS_SRC = os.path.join(WS, "src")
SIM_CYCLONEDDS_URI = f"file://{WS_SRC}/mujuco_sim/config/cyclonedds_lo.xml"
FAST_LIO_DELAY_SECONDS = 8.0  # with start_sim:=true: let the sim and controller come up first


def localization_actions(map_path, initial_pose, wait_for_initial_pose, python, rviz_config):
    fast_lio_launch = PathJoinSubstitution([FindPackageShare("fast_lio"), "launch", "mapping.launch.py"])
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(fast_lio_launch),
            launch_arguments={
                "config_path": os.path.join(WS_SRC, "FAST_LIO_ROS2", "config"),
                "config_file": "mid360.yaml",
                "rviz": "true",
                "rviz_cfg": rviz_config,
                "use_sim_time": "false",
            }.items(),
        ),
        # Waits for FAST-LIO's first scan by itself, so it can start together with it.
        Node(
            package="mujuco_sim",
            executable="global_localization",
            name="global_localization_node",
            output="screen",
            # open3d lives in the venv, not in system Python
            prefix=python,
            parameters=[{
                "map_path": map_path,
                "initial_pose": ParameterValue(initial_pose, value_type=str),  # node parses "[x, y, yaw]"
                "wait_for_initial_pose": ParameterValue(wait_for_initial_pose, value_type=bool),
            }],
        ),
    ]


def generate_launch_description():
    domain = LaunchConfiguration("domain")
    map_path = LaunchConfiguration("map_path")
    initial_pose = LaunchConfiguration("initial_pose")
    wait_for_initial_pose = LaunchConfiguration("wait_for_initial_pose")
    python = LaunchConfiguration("python")
    start_sim = LaunchConfiguration("start_sim")

    package_share = FindPackageShare("mujuco_sim")
    g1_nav_launch = PathJoinSubstitution([package_share, "launch", "g1_nav_sim.launch.py"])
    args = (map_path, initial_pose, wait_for_initial_pose, python,
            PathJoinSubstitution([package_share, "rviz", "localization.rviz"]))

    return LaunchDescription([
        DeclareLaunchArgument("domain", default_value="1"),
        DeclareLaunchArgument(
            "start_sim", default_value="false",
            description="true: also start MuJoCo + g1_ctrl, and FAST-LIO after a delay",
        ),
        DeclareLaunchArgument(
            "map_path",
            default_value=os.path.join(WS_SRC, "maps", "vln_fastlio_map.pcd"),
            description="Saved FAST-LIO map (.pcd) to localize against",
        ),
        DeclareLaunchArgument(
            "initial_pose", default_value="[0.0, 0.0, 0.0]",
            description="Initial guess [x, y, yaw] of FAST-LIO's start pose in the map (m, m, rad)",
        ),
        DeclareLaunchArgument(
            "wait_for_initial_pose", default_value="false",
            description="true: ignore initial_pose and wait for RViz '2D Pose Estimate'",
        ),
        DeclareLaunchArgument(
            "python", default_value=os.path.join(WS, ".venv", "bin", "python"),
            description="Python interpreter with open3d installed (the uv venv)",
        ),
        SetEnvironmentVariable("ROS_DOMAIN_ID", domain),
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp"),
        SetEnvironmentVariable("CYCLONEDDS_URI", SIM_CYCLONEDDS_URI),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(g1_nav_launch),
            condition=IfCondition(start_sim),
            launch_arguments={
                "network": "lo",
                "domain": domain,
                "input": "keyboard",
                "g1_ctrl_terminal": "true",
            }.items(),
        ),
        TimerAction(
            period=FAST_LIO_DELAY_SECONDS,
            actions=localization_actions(*args),
            condition=IfCondition(start_sim),
        ),
        GroupAction(localization_actions(*args), condition=UnlessCondition(start_sim)),
    ])
