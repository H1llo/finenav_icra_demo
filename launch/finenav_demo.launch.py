from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue

DEFAULT_EXP1_DIR = "/home/h1llo/Desktop/毕设实验数据/实验1"
DEFAULT_MAP_FILE = f"{DEFAULT_EXP1_DIR}/wheelchair.ot"
DEFAULT_BAG_FILE = f"{DEFAULT_EXP1_DIR}/rosbag2_2026_11_30-15_37_11"
DEFAULT_RVIZ_CONFIG = "/home/h1llo/Desktop/global_planning_viz.rviz"

# Replay only sensor/localization topics; exclude empty /global_map_viz (PointCloud2)
# and /global_path / /goal_pose recorded in the bag so they do not conflict with live outputs.
BAG_REPLAY_TOPICS = [
    "/localization_pose",
    "/cloud_registered_body",
    "/cloud_registered",
    "/Odometry",
    "/map",
    "/tf",
    "/tf_static",
]


def _build_actions(context):
    actions = []
    play_bag = LaunchConfiguration("play_bag").perform(context).lower() == "true"
    bag_file = LaunchConfiguration("bag_file").perform(context).strip()
    bag_rate = LaunchConfiguration("bag_rate").perform(context).strip()
    bag_loop = LaunchConfiguration("bag_loop").perform(context).lower() == "true"
    use_sim_time_str = LaunchConfiguration("use_sim_time").perform(context).lower()
    use_sim_time = (use_sim_time_str == "true") or (play_bag and bool(bag_file))

    actions.append(
        Node(
            package="finenav_demo",
            executable="finenav_demo",
            output="screen",
            parameters=[
                ParameterFile(LaunchConfiguration("params_file"), allow_substs=True),
                {
                    "use_sim_time": use_sim_time,
                    "enable_local_planner": ParameterValue(
                        LaunchConfiguration("enable_local_planner"), value_type=bool
                    ),
                },
            ],
        )
    )

    if play_bag and bag_file:
        cmd = [
            "ros2",
            "bag",
            "play",
            bag_file,
            "--clock",
            "--rate",
            bag_rate,
            "--topics",
            *BAG_REPLAY_TOPICS,
        ]
        if bag_loop:
            cmd.append("--loop")
        actions.append(ExecuteProcess(cmd=cmd, output="screen"))

    if LaunchConfiguration("rviz").perform(context).lower() == "true":
        rviz_config = LaunchConfiguration("rviz_config").perform(context)
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": use_sim_time}],
                output="screen",
            )
        )

    return actions


def generate_launch_description():
    package_dir = Path(get_package_share_directory("finenav_demo"))
    return LaunchDescription([
        DeclareLaunchArgument(
            "map_file",
            default_value=DEFAULT_MAP_FILE,
            description="IGOT v1 NDT map path",
        ),
        DeclareLaunchArgument(
            "map_resolution",
            default_value="0.05",
            description="Local grid resolution; must match the NDT file",
        ),
        DeclareLaunchArgument(
            "enable_local_planner",
            default_value="false",
            description="Enable local MPPI planner; false runs global-only planning",
        ),
        DeclareLaunchArgument(
            "play_bag",
            default_value="true",
            description="Play the ROS 2 bag alongside finenav_demo with --clock",
        ),
        DeclareLaunchArgument(
            "bag_file",
            default_value=DEFAULT_BAG_FILE,
            description="ROS 2 bag directory to play when play_bag is true",
        ),
        DeclareLaunchArgument(
            "bag_rate",
            default_value="1.0",
            description="Playback rate passed to ros2 bag play",
        ),
        DeclareLaunchArgument(
            "bag_loop",
            default_value="false",
            description="Loop ros2 bag playback",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use /clock simulation time (automatically enabled when play_bag is true)",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Launch RViz2 with rviz_config",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=DEFAULT_RVIZ_CONFIG,
            description="RViz2 configuration file path",
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value=str(package_dir / "config" / "finenav_demo.yaml"),
            description="ROS 2 parameters for the demo and Engine components",
        ),
        OpaqueFunction(function=_build_actions),
    ])
