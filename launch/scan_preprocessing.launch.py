from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_name = "object_detector"  
    param_path = os.path.join(
        get_package_share_directory(pkg_name),
        "config",
        "scan_preprocessing.yaml"
    )

    return LaunchDescription([
        Node(
            package=pkg_name,
            executable="scan_preprocessing",
            name="scan_preprocessing",
            output="screen",
            parameters=[param_path],
        )
    ])
