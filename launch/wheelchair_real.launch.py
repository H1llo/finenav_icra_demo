from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_dir = Path(get_package_share_directory("finenav_demo"))
    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value=str(package_dir / "config" / "wheelchair_real.yaml"),
            description="ROS 2 parameters for wheelchair navigation",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="false",
            description="Launch RViz2 with rviz_config",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=str(Path(get_package_share_directory("rviz_common")) / "default.rviz"),
            description="RViz2 configuration file path",
        ),
        Node(
            package="finenav_demo",
            executable="finenav_wheelchair_demo",
            output="screen",
            parameters=[LaunchConfiguration("params_file")],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", LaunchConfiguration("rviz_config")],
            output="screen",
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
