"""
F1TENTH DWA-Stanley 컨트롤러 런치 파일
"""

import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import yaml


def generate_launch_description():
    # 패키지 경로 설정
    pkg_dir = get_package_share_directory('f1tenth_dwa_pkg')
    default_config_path = os.path.join(pkg_dir, 'config', 'dwa_config.yaml')
    
    # 런치 파라미터 정의
    config_path_arg = DeclareLaunchArgument(
        'config_path',
        default_value=default_config_path,
        description='Path to the DWA controller configuration file'
    )
    
    # 설정 파일 로드
    with open(default_config_path, 'r') as f:
        config = yaml.safe_load(f)
    
    # DWA 컨트롤러 노드
    dwa_controller_node = Node(
        package='f1tenth_dwa_pkg',
        executable='dwa_stanley_node',
        name='dwa_stanley_controller',
        output='screen',
        parameters=[
            config
        ]
    )
    
    # RVIZ2 노드
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_dir, 'rviz', 'dwa_stanley.rviz')],
        output='screen'
    )
    
    # 런치 설명 생성
    return LaunchDescription([
        config_path_arg,
        dwa_controller_node,
        rviz_node
    ]) 