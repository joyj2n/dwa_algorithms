#!/usr/bin/env python3

"""
Launch file for DWA and Stanley controller with visualization
"""

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    """Generate launch description for DWA and Stanley controller"""
    
    package_name = 'f1tenth_dwa_package'
    
    # Get package directory
    pkg_dir = get_package_share_directory(package_name)
    
    # Path to RViz config
    rviz_config = os.path.join(pkg_dir, 'rviz', 'dwa_visualization.rviz')
    
    # Path to parameter files
    dwa_params = os.path.join(pkg_dir, 'config', 'dwa_params.yaml')
    stanley_params = os.path.join(pkg_dir, 'config', 'stanley_params.yaml')
    
    # Controller node
    controller_node = Node(
        package=package_name,
        executable='dwa_stanley_controller',
        name='dwa_stanley_controller',
        output='screen',
        parameters=[dwa_params, stanley_params],
        remappings=[
            ('/scan', '/scan'),
            ('/odom', '/odom'),
            ('/global_path', '/global_path'),
            ('/drive', '/drive')
        ]
    )
    
    # Visualization node
    visualization_node = Node(
        package=package_name,
        executable='rviz2_visualization',
        name='dwa_visualization',
        output='screen',
        parameters=[{
            'global_path_topic': '/global_path',
            'candidates_topic': '/dwa/candidates',
            'best_trajectory_topic': '/dwa/best_trajectory'
        }]
    )
    
    # RViz2 node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen'
    )
    
    return LaunchDescription([
        controller_node,
        visualization_node,
        rviz_node
    ]) 