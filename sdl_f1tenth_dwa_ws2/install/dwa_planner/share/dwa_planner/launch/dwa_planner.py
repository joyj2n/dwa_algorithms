from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Parameters
    package_name = 'dwa_planner'
    
    # Path to global path file
    global_path_file = LaunchConfiguration('global_path_file')
    
    # Planner parameters
    max_speed = LaunchConfiguration('max_speed')
    min_speed = LaunchConfiguration('min_speed')
    max_accel = LaunchConfiguration('max_accel')
    max_dyaw_rate = LaunchConfiguration('max_dyaw_rate')
    max_delta = LaunchConfiguration('max_delta')
    stanley_k_gain = LaunchConfiguration('stanley_k_gain')
    controller_freq = LaunchConfiguration('controller_freq')
    use_cython_dwa = LaunchConfiguration('use_cython_dwa')
    
    return LaunchDescription([
        # Launch Arguments
        DeclareLaunchArgument(
            'global_path_file',
            default_value='global_path.npy',
            description='Global path file (npy format)'
        ),
        
        DeclareLaunchArgument(
            'max_speed',
            default_value='5.0',
            description='Maximum speed (m/s)'
        ),
        
        DeclareLaunchArgument(
            'min_speed',
            default_value='0.0',
            description='Minimum speed (m/s)'
        ),
        
        DeclareLaunchArgument(
            'max_accel',
            default_value='5.0',
            description='Maximum acceleration (m/s²)'
        ),
        
        DeclareLaunchArgument(
            'max_dyaw_rate',
            default_value='2.0',
            description='Maximum yaw rate (rad/s)'
        ),
        
        DeclareLaunchArgument(
            'max_delta',
            default_value='0.6',
            description='Maximum steering angle (rad)'
        ),
        
        DeclareLaunchArgument(
            'stanley_k_gain',
            default_value='1.0',
            description='Stanley controller gain'
        ),
        
        DeclareLaunchArgument(
            'controller_freq',
            default_value='10.0',
            description='Controller frequency (Hz)'
        ),
        
        DeclareLaunchArgument(
            'use_cython_dwa',
            default_value='true',
            description='Whether to use Cython DWA implementation (true) or Python implementation (false)'
        ),
        
        # DWA Planner Node
        Node(
            package=package_name,
            # Use the executable name directly instead of package-based lookup
            executable='dwa_planner_node',
            name='dwa_planner_node',
            output='screen',
            parameters=[{
                'global_path_file': global_path_file,
                'max_speed': max_speed,
                'min_speed': min_speed,
                'max_accel': max_accel,
                'max_dyaw_rate': max_dyaw_rate,
                'max_delta': max_delta,
                'stanley_k_gain': stanley_k_gain,
                'controller_freq': controller_freq,
                'heading_cost_gain': 0.8,
                'velocity_cost_gain': 0.3,
                'obstacle_cost_gain': 1.5,
                'path_cost_gain': 0.8,
                'min_obstacle_dist': 0.5,
                'dwa_predict_time': 2.0,
                'dwa_dt': 0.1,
                'vehicle_length': 0.3,
                'vehicle_width': 0.2,
                'goal_tolerance': 0.5,
                'use_cython_dwa': use_cython_dwa
            }]
        )
    ])
