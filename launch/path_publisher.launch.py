#!/usr/bin/env python3
"""
Launch file for path_publisher with path_repository
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # Get the package directory
    pkg_dir = get_package_share_directory('object_detector')
    config_dir = os.path.join(pkg_dir, 'config')
    
    # Path to config file
    path_publisher_config = os.path.join(config_dir, 'path_publisher.yaml')
    scan_preprocessing_config = os.path.join(config_dir, 'scan_preprocessing.yaml')
    
    # Create the launch description
    ld = LaunchDescription()
    
    # Node: path_publisher
    # (path_repository is initialized internally by path_publisher)
    path_publisher_node = Node(
        package='object_detector',
        executable='path_publisher',
        name='path_publisher',
        parameters=[path_publisher_config],
        output='screen',
    )
    
    ld.add_action(path_publisher_node)
    
    return ld
