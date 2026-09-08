from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("fastrak_control"),
        "config",
        "fastrak.yaml",
    )
    return LaunchDescription(
        [
            Node(
                package="fastrak_control",
                executable="driver_node",
                name="fastrak_driver",
                output="screen",
                parameters=[config],
            )
        ]
    )
