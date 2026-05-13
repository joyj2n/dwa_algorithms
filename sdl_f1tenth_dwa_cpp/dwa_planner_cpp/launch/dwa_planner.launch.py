#!/usr/bin/env python3

# Copyright (c) 2024 SDL (System Dynamics Lab) @ Pusan National University
# All rights reserved.

import os
from ament_index_python.packages import get_package_share_directory
import launch
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # 패키지 경로 가져오기
    pkg_dir = get_package_share_directory('dwa_planner_cpp')
    
    # 설정 파일 경로
    config_file = os.path.join(pkg_dir, 'config', 'dwa_params.yaml')
    
    # Launch Arguments
    path_file_arg = DeclareLaunchArgument(
        'path_file',
        default_value='',
        description='Path to the NPY file containing the global path'
    )
    
    # DWA Planner 노드
    dwa_planner_node = Node(
        package='dwa_planner_cpp',
        executable='dwa_planner_node',
        name='dwa_planner_node',
        output='screen',
        parameters=[
            config_file,
            {
                'path_file': LaunchConfiguration('path_file')
            }
        ],
        emulate_tty=True
    )
    
    return LaunchDescription([
        path_file_arg,
        dwa_planner_node
    ]) 