from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory("valhalla_wayfarer")
    params = os.path.join(pkg_share, "config", "valhalla_wayfarer.yaml")

    return LaunchDescription([
        Node(
            package="valhalla_wayfarer",
            executable="valhalla_wayfarer_node",
            name="valhalla_wayfarer",
            output="screen",
            parameters=[params],
        )
    ])