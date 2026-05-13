#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Find package directory
    pkg_dir = get_package_share_directory('dwa_planner_stanley')
    
    # Create launch configuration variables
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    global_frame = LaunchConfiguration('global_frame', default='map')
    vehicle_frame = LaunchConfiguration('vehicle_frame', default='base_link')
    
    # Declare launch arguments
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )
    
    declare_global_frame = DeclareLaunchArgument(
        'global_frame',
        default_value='map',
        description='Name of the global reference frame'
    )
    
    declare_vehicle_frame = DeclareLaunchArgument(
        'vehicle_frame',
        default_value='base_link',
        description='Name of the vehicle reference frame'
    )
    
    # Create visualization node
    visualization_node = Node(
        package='dwa_planner_stanley',
        executable='visualization_node',
        name='visualization_node',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'global_frame': global_frame},
            {'vehicle_frame': vehicle_frame},
            {'topics.global_path': '/global_path'},
            {'topics.trajectory': '/trajectory'},
            {'topics.candidate_trajectories': '/candidate_trajectories'},
            {'topics.odom': '/odom'},
            {'viz.vehicle_length': 0.4},
            {'viz.vehicle_width': 0.2},
            {'viz.vehicle_height': 0.1},
            {'viz.trajectory_width': 0.05},
            {'viz.path_width': 0.03},
            {'viz.candidate_width': 0.02},
        ],
    )
    
    # Create RViz2 node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_dir, 'config', 'dwa_stanley.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
    )
    
    # Create the launch description
    ld = LaunchDescription()
    
    # Add launch arguments
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_global_frame)
    ld.add_action(declare_vehicle_frame)
    
    # Add nodes to launch
    ld.add_action(visualization_node)
    ld.add_action(rviz_node)
    
    return ld 