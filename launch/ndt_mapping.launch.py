from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _build_mapping_node(context):
    params_file = LaunchConfiguration("params_file").perform(context)
    output_map_file = LaunchConfiguration("output_map_file").perform(context)
    map_file = LaunchConfiguration("map_file").perform(context)

    parameters = [params_file]
    if output_map_file or map_file:
        override = {}
        ndt_params = {}
        if output_map_file:
            override["/finenav_ndt_mapping"] = {
                "ros__parameters": {"save_map_path": output_map_file}
            }
            ndt_params["output_map_file"] = output_map_file
        if map_file:
            ndt_params["map_file"] = map_file
        if ndt_params:
            override["/finenav_ndt_mapping/ndt_hierarchical_map"] = {
                "ros__parameters": {"ndt_hierarchical_map": ndt_params}
            }
        with tempfile.NamedTemporaryFile(
            mode="w", prefix="finenav_ndt_mapping_", suffix=".yaml", delete=False
        ) as handle:
            yaml.safe_dump(override, handle)
            parameters.append(handle.name)

    return [
        Node(
            package="finenav_demo",
            executable="finenav_ndt_mapping",
            output="screen",
            parameters=parameters,
        )
    ]


def generate_launch_description():
    package_dir = Path(get_package_share_directory("finenav_demo"))
    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=str(package_dir / "config" / "ndt_mapping.yaml"),
            description="ROS 2 parameters for NDT .ot map building",
        ),
        DeclareLaunchArgument(
            "output_map_file",
            default_value="",
            description="Optional override path for saving the complete IGOT v1 .ot map",
        ),
        DeclareLaunchArgument(
            "map_file",
            default_value="",
            description="Optional existing .ot map to load and extend incrementally",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="Launch RViz2 preconfigured for /global_map_viz and /local_map_viz",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=str(package_dir / "config" / "ndt_mapping.rviz"),
            description="RViz2 configuration file path",
        ),
        OpaqueFunction(function=_build_mapping_node),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", LaunchConfiguration("rviz_config")],
            output="screen",
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
