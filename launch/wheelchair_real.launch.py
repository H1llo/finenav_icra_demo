from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    share = Path(get_package_share_directory('finenav_demo'))
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=str(share / 'config' / 'wheelchair_real.yaml')),
        Node(package='finenav_demo', executable='finenav_wheelchair_demo', output='screen',
             parameters=[LaunchConfiguration('params_file')]),
    ])
