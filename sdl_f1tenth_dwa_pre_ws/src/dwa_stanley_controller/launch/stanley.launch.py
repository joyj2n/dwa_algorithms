from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Get package directory
    pkg_dir = get_package_share_directory('dwa_stanley_controller')
    
    # Parameters files
    stanley_params_file = os.path.join(pkg_dir, 'config', 'stanley_params.yaml')
    
    # Use parameters from YAML file
    stanley_controller_node = Node(
        package='dwa_stanley_controller',
        executable='stanley_controller',
        name='stanley_controller',
        output='screen',
        parameters=[stanley_params_file]
    )
    
    # Launch description
    ld = LaunchDescription()
    
    # Add nodes to launch description
    ld.add_action(stanley_controller_node)
    
    return ld