from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('finenav_demo'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=str(share / 'config' / 'wheelchair_real.yaml'),
            description='ROS 2 parameters for wheelchair STVL navigation',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Launch RViz2 with rviz_config',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=str(share / 'config' / 'wheelchair_real.rviz'),
            description='RViz2 configuration file path',
        ),
        Node(
            package='finenav_demo',
            executable='odom_to_twist_node',
            output='screen',
            parameters=[{
                'odom_topic': '/Odometry',
                'twist_topic': '/odom_twist',
            }],
        ),
        Node(
            package='finenav_demo',
            executable='finenav_wheelchair_demo',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            output='screen',
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
