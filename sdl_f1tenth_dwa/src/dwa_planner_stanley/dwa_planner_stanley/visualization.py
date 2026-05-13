#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.exceptions import ParameterAlreadyDeclaredException

from nav_msgs.msg import Path, Odometry
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, Vector3, Quaternion, TransformStamped
from std_msgs.msg import ColorRGBA, Header
from tf2_ros import TransformBroadcaster
import tf_transformations

import numpy as np
import math

class VisualizationNode(Node):
    """
    ROS2 Node for visualization of paths and trajectories
    """
    def __init__(self):
        super().__init__('visualization_node')
        
        # Declare parameters
        self.declare_params()
        
        # Get parameters
        self.use_sim_time = self.get_parameter('use_sim_time').value
        self.global_frame = self.get_parameter('global_frame').value
        self.vehicle_frame = self.get_parameter('vehicle_frame').value
        
        # Topic names
        self.global_path_topic = self.get_parameter('topics.global_path').value
        self.trajectory_topic = self.get_parameter('topics.trajectory').value
        self.candidate_trajectories_topic = self.get_parameter('topics.candidate_trajectories').value
        
        # Robot model parameters
        self.robot_length = self.get_parameter('robot_model.length').value
        self.robot_width = self.get_parameter('robot_model.width').value
        self.robot_wheel_radius = self.get_parameter('robot_model.wheel_radius').value
        
        # Create subscribers
        self.global_path_sub = self.create_subscription(
            Path,
            self.global_path_topic,
            self.global_path_callback,
            10
        )
        
        self.trajectory_sub = self.create_subscription(
            Path,
            self.trajectory_topic,
            self.trajectory_callback,
            10
        )
        
        self.candidate_trajectories_sub = self.create_subscription(
            MarkerArray,
            self.candidate_trajectories_topic,
            self.candidate_trajectories_callback,
            10
        )
        
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10
        )
        
        # Create publishers
        self.vehicle_marker_pub = self.create_publisher(
            Marker,
            '/vehicle_marker',
            10
        )
        
        # Create timer for visualization update
        self.visualization_timer = self.create_timer(0.1, self.visualization_timer_callback)
        
        # Initialize vehicle state
        self.vehicle_x = 0.0
        self.vehicle_y = 0.0
        self.vehicle_yaw = 0.0
        
        # Log initialization
        self.get_logger().info('Visualization Node initialized')
    
    def declare_params(self):
        """
        Declare parameters with exception handling for already declared parameters
        """
        param_list = [
            ('use_sim_time', True),
            ('global_frame', 'map'),
            ('vehicle_frame', 'base_link'),
            ('topics.global_path', '/global_path'),
            ('topics.trajectory', '/trajectory'),
            ('topics.candidate_trajectories', '/candidate_trajectories'),
            ('robot_model.length', 0.5),
            ('robot_model.width', 0.3),
            ('robot_model.wheel_radius', 0.1)
        ]
        
        for name, default_value in param_list:
            try:
                self.declare_parameter(name, default_value)
            except ParameterAlreadyDeclaredException:
                # Parameter already declared, just continue
                pass
    
    def global_path_callback(self, msg):
        """
        Callback for global path message
        
        Args:
            msg (Path): Path message containing global path
        """
        self.get_logger().debug(f'Received global path with {len(msg.poses)} points')
    
    def trajectory_callback(self, msg):
        """
        Callback for trajectory message
        
        Args:
            msg (Path): Path message containing trajectory
        """
        self.get_logger().debug(f'Received trajectory with {len(msg.poses)} points')
    
    def candidate_trajectories_callback(self, msg):
        """
        Callback for candidate trajectories message
        
        Args:
            msg (MarkerArray): MarkerArray message containing candidate trajectories
        """
        self.get_logger().debug(f'Received {len(msg.markers)} candidate trajectories')
    
    def odom_callback(self, msg):
        """
        Callback for odometry message
        
        Args:
            msg (Odometry): Odometry message
        """
        # Extract position
        self.vehicle_x = msg.pose.pose.position.x
        self.vehicle_y = msg.pose.pose.position.y
        
        # Extract orientation
        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        
        # Convert quaternion to Euler angles
        euler = tf_transformations.euler_from_quaternion([qx, qy, qz, qw])
        self.vehicle_yaw = euler[2]
    
    def visualization_timer_callback(self):
        """
        Timer callback for visualization update
        """
        self.publish_vehicle_marker()
    
    def publish_vehicle_marker(self):
        """
        Publish vehicle marker
        """
        # Create marker for vehicle body
        marker = Marker()
        marker.header.frame_id = self.global_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "vehicle"
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        
        # Set marker pose
        marker.pose.position.x = self.vehicle_x
        marker.pose.position.y = self.vehicle_y
        marker.pose.position.z = 0.1
        
        # Convert yaw to quaternion
        q = tf_transformations.quaternion_from_euler(0, 0, self.vehicle_yaw)
        marker.pose.orientation.x = q[0]
        marker.pose.orientation.y = q[1]
        marker.pose.orientation.z = q[2]
        marker.pose.orientation.w = q[3]
        
        # Set marker scale
        marker.scale.x = self.robot_length
        marker.scale.y = self.robot_width
        marker.scale.z = 0.1
        
        # Set marker color
        marker.color.r = 0.0
        marker.color.g = 0.5
        marker.color.b = 1.0
        marker.color.a = 0.8
        
        # Publish marker
        self.vehicle_marker_pub.publish(marker)
        
        # Create wheel markers
        self.publish_wheel_markers()
    
    def publish_wheel_markers(self):
        """
        Publish wheel markers
        """
        # Wheel positions relative to vehicle center
        wheel_positions = [
            [self.robot_length/2 - self.robot_wheel_radius, -self.robot_width/2 - self.robot_wheel_radius/2],  # Front left
            [self.robot_length/2 - self.robot_wheel_radius, self.robot_width/2 + self.robot_wheel_radius/2],   # Front right
            [-self.robot_length/2 + self.robot_wheel_radius, -self.robot_width/2 - self.robot_wheel_radius/2], # Rear left
            [-self.robot_length/2 + self.robot_wheel_radius, self.robot_width/2 + self.robot_wheel_radius/2],  # Rear right
        ]
        
        for i, (dx, dy) in enumerate(wheel_positions):
            # Rotate wheel position by vehicle yaw
            rotated_dx = dx * math.cos(self.vehicle_yaw) - dy * math.sin(self.vehicle_yaw)
            rotated_dy = dx * math.sin(self.vehicle_yaw) + dy * math.cos(self.vehicle_yaw)
            
            # Create wheel marker
            marker = Marker()
            marker.header.frame_id = self.global_frame
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "wheels"
            marker.id = i + 1
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            
            # Set marker pose
            marker.pose.position.x = self.vehicle_x + rotated_dx
            marker.pose.position.y = self.vehicle_y + rotated_dy
            marker.pose.position.z = 0.0
            
            # Set orientation (wheels are upright cylinders)
            marker.pose.orientation.x = 0.0
            marker.pose.orientation.y = 0.0
            marker.pose.orientation.z = 0.0
            marker.pose.orientation.w = 1.0
            
            # Set marker scale
            marker.scale.x = 2 * self.robot_wheel_radius
            marker.scale.y = 2 * self.robot_wheel_radius
            marker.scale.z = 0.05
            
            # Set marker color
            marker.color.r = 0.2
            marker.color.g = 0.2
            marker.color.b = 0.2
            marker.color.a = 1.0
            
            # Publish marker
            self.vehicle_marker_pub.publish(marker)

def main(args=None):
    rclpy.init(args=args)
    node = VisualizationNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main() 