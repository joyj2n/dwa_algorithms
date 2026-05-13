#!/usr/bin/env python3

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os
import yaml

def generate_launch_description():
    pkg_dwa_planner_stanley = get_package_share_directory('dwa_planner_stanley')
    
    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    dwa_config = LaunchConfiguration('dwa_config', default=os.path.join(pkg_dwa_planner_stanley, 'config', 'dwa_params.yaml'))
    stanley_config = LaunchConfiguration('stanley_config', default=os.path.join(pkg_dwa_planner_stanley, 'config', 'stanley_params.yaml'))
    path_file = LaunchConfiguration('path_file', default=os.path.join(pkg_dwa_planner_stanley, 'path', 'default.npy'))
    rviz_config = LaunchConfiguration('rviz_config', default=os.path.join(pkg_dwa_planner_stanley, 'rviz', 'dwa_stanley.rviz'))
    use_cpp_dwa = LaunchConfiguration('use_cpp_dwa', default='true')
    use_rviz = LaunchConfiguration('use_rviz', default='false')
    
    # Load DWA params from YAML file
    with open(os.path.join(pkg_dwa_planner_stanley, 'config', 'dwa_params.yaml'), 'r') as f:
        dwa_params = yaml.safe_load(f)['dwa_params']
    
    # Load Stanley params from YAML file
    with open(os.path.join(pkg_dwa_planner_stanley, 'config', 'stanley_params.yaml'), 'r') as f:
        stanley_params = yaml.safe_load(f)['stanley_params']
    
    # Test Publisher Node (가상 오도메트리 발행)
    test_publisher_node = Node(
        package='dwa_planner_stanley',
        executable='test_publisher.py',
        name='test_publisher',
        output='screen'
    )
    
    # C++ DWA Core Node
    dwa_core_node = Node(
        package='dwa_planner_stanley',
        executable='dwa_core_node',
        name='dwa_core_node',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'update_rate': dwa_params['update_rate'],
                'max_speed': dwa_params['max_speed'],
                'min_speed': dwa_params['min_speed'],
                'max_accel': dwa_params['max_acceleration'],
                'max_steering': dwa_params['max_steering_angle'],
                'max_steering_rate': dwa_params['max_steering_rate'],
                'dt': dwa_params['dt'],
                'predict_time': dwa_params['predict_time'],
                'global_frame': 'map',
                'goal_weight': dwa_params['weight_goal'],
                'speed_weight': dwa_params['weight_speed'],
                'obstacle_weight': dwa_params['weight_obstacle'],
                'steering_weight': dwa_params['weight_steering'],
                'wheelbase': dwa_params['wheelbase'],
            }
        ],
        remappings=[
            ('odom', '/odom'),
            ('goal_point', '/goal_point'),
            ('trajectory', '/trajectory'),
            ('dwa_trajectory', '/dwa_trajectory'),
        ]
    )
    
    # Python DWA Stanley Node
    dwa_stanley_node = Node(
        package='dwa_planner_stanley',
        executable='dwa_stanley_node.py',
        name='dwa_stanley_node',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'path_file': path_file,
                'update_rate': dwa_params['update_rate'],
                'global_frame': 'map',
                'vehicle_frame': 'base_link',
                'publish_tf': True,
                'use_cpp_dwa': use_cpp_dwa,
                'topics.odom': '/odom',
                'topics.cmd_vel': '/cmd_vel',
                'topics.global_path': '/global_path',
                'topics.trajectory': '/trajectory',
                'topics.candidate_trajectories': '/candidate_trajectories',
                # DWA parameters
                'dwa.max_speed': dwa_params['max_speed'],
                'dwa.min_speed': dwa_params['min_speed'],
                'dwa.max_yaw_rate': dwa_params['max_yaw_rate'],
                'dwa.max_acceleration': dwa_params['max_acceleration'],
                'dwa.velocity_resolution': dwa_params['velocity_resolution'],
                'dwa.yaw_rate_resolution': dwa_params['yaw_rate_resolution'],
                'dwa.dt': dwa_params['dt'],
                'dwa.predict_time': dwa_params['predict_time'],
                'dwa.goal_tolerance': dwa_params['goal_tolerance'],
                'dwa.stop_speed': dwa_params['stop_speed'],
                'dwa.robot_radius': dwa_params['robot_radius'],
                'dwa.weight_goal': dwa_params['weight_goal'],
                'dwa.weight_speed': dwa_params['weight_speed'],
                'dwa.weight_obstacle': dwa_params['weight_obstacle'],
                'dwa.weight_steering': dwa_params['weight_steering'],
                'dwa.wheelbase': dwa_params['wheelbase'],
                'dwa.max_steering_angle': dwa_params['max_steering_angle'],
                'dwa.max_steering_rate': dwa_params['max_steering_rate'],
                'dwa.look_ahead_point': dwa_params['look_ahead_point'],
                # Stanley parameters
                'stanley.gain': stanley_params['gain'],
                'stanley.k_softness': stanley_params['k_softness'],
                'stanley.steering_limit': stanley_params['steering_limit'],
                'stanley.max_speed': stanley_params['max_speed'],
                'stanley.min_speed': stanley_params['min_speed'],
                'stanley.wheelbase': stanley_params['wheelbase'],
            }
        ]
    )
    
    # Visualization Node
    visualization_node = Node(
        package='dwa_planner_stanley',
        executable='visualization_node.py',
        name='visualization_node',
        output='screen',
        parameters=[
            {
                'use_sim_time': use_sim_time,
                'global_frame': 'map',
                'vehicle_frame': 'base_link',
                'topics.global_path': '/global_path',
                'topics.trajectory': '/trajectory',
                'topics.candidate_trajectories': '/candidate_trajectories',
                'robot_model.length': 0.5,
                'robot_model.width': 0.3,
                'robot_model.wheel_radius': 0.1,
            }
        ]
    )
    
    # RViz2 (optional)
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
        condition=IfCondition(use_rviz)
    )
    
    return LaunchDescription([
        # Launch arguments
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock if true'),
        
        DeclareLaunchArgument(
            'dwa_config',
            default_value=os.path.join(pkg_dwa_planner_stanley, 'config', 'dwa_params.yaml'),
            description='Path to DWA parameters YAML file'),
        
        DeclareLaunchArgument(
            'stanley_config',
            default_value=os.path.join(pkg_dwa_planner_stanley, 'config', 'stanley_params.yaml'),
            description='Path to Stanley parameters YAML file'),
        
        DeclareLaunchArgument(
            'path_file',
            default_value=os.path.join(pkg_dwa_planner_stanley, 'path', 'default.npy'),
            description='Path to global path file (numpy .npy format)'),
        
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(pkg_dwa_planner_stanley, 'rviz', 'dwa_stanley.rviz'),
            description='Path to RViz config file'),
            
        DeclareLaunchArgument(
            'use_cpp_dwa',
            default_value='true',
            description='Use C++ DWA core implementation'),
            
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Launch RViz2 for visualization'),
        
        # Nodes
        test_publisher_node,  # 추가된 테스트 발행 노드
        dwa_core_node,
        dwa_stanley_node,
        visualization_node,
        rviz_node,
    ]) 