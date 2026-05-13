#!/usr/bin/env python3

import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

from nav_msgs.msg import Odometry, Path
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Point, PoseStamped, Quaternion
from visualization_msgs.msg import Marker
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from builtin_interfaces.msg import Time

class StanleyController(Node):
    """
    Stanley Controller for F1TENTH using ROS2 Foxy.
    This class implements the Stanley algorithm for path tracking.
    Students should modify the stanley_control() method to implement their own Stanley algorithm.
    """
    
    def __init__(self):
        super().__init__('stanley_controller')
        
        # Load parameters
        self.declare_parameters(
            namespace='',
            parameters=[
                ('k', 0.5),                   # Control gain for cross-track error
                ('k_soft', 1.0),              # Softening constant
                ('wheelbase', 0.33),          # Vehicle wheelbase (m)
                ('max_steer', 0.5),           # Maximum steering angle (rad)
                ('target_speed', 3.0),        # Target speed (m/s)
                ('lookahead_distance', 1.0),  # Lookahead distance for path tracking (m)
                ('dt', 0.1)                   # Time step (s)
            ]
        )
        
        # Get parameters
        self.k = self.get_parameter('k').value
        self.k_soft = self.get_parameter('k_soft').value
        self.wheelbase = self.get_parameter('wheelbase').value
        self.max_steer = self.get_parameter('max_steer').value
        self.target_speed = self.get_parameter('target_speed').value
        self.lookahead_distance = self.get_parameter('lookahead_distance').value
        self.dt = self.get_parameter('dt').value
        
        # Current state
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        
        # Reference path
        self.path = None
        self.target_path_idx = 0
        
        # TF buffer
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Quality of Service settings
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            durability=QoSDurabilityPolicy.VOLATILE
        )
        
        # Publishers and Subscribers
        self.drive_pub = self.create_publisher(
            AckermannDriveStamped, 
            '/drive', 
            qos_profile
        )
        
        self.target_point_pub = self.create_publisher(
            Marker, 
            '/stanley_target', 
            qos_profile
        )
        
        # Subscribe to odometry from particle filter
        self.odom_sub = self.create_subscription(
            Odometry,
            '/pf/pose/odom',  # Particle filter odometry topic
            self.odom_callback,
            qos_profile
        )
        
        # Subscribe to reference path
        self.path_sub = self.create_subscription(
            Path,
            '/reference_path',
            self.path_callback,
            qos_profile
        )
        
        # Timer for control loop
        self.timer = self.create_timer(self.dt, self.control_loop)
        
        self.get_logger().info("Stanley Controller initialized")
    
    def odom_callback(self, msg):
        """Update current state from odometry message (from particle filter)"""
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        
        # Extract yaw from quaternion
        quaternion = (
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w
        )
        self.yaw = self.euler_from_quaternion(quaternion)[2]  # Extract yaw
        
        # Current velocity
        self.v = math.sqrt(msg.twist.twist.linear.x**2 + msg.twist.twist.linear.y**2)
    
    def path_callback(self, msg):
        """Store the reference path"""
        self.path = msg
        self.target_path_idx = 0  # Reset target index
    
    def control_loop(self):
        """Main control loop that runs Stanley control algorithm"""
        if self.path is None or len(self.path.poses) < 2:
            self.get_logger().warning("No reference path available")
            return
        
        # Update target path index
        self.target_path_idx = self.find_target_path_point()
        
        # Apply Stanley control
        steering_angle = self.stanley_control()
        
        # Publish control command
        self.publish_drive_command(self.target_speed, steering_angle)
        
        # Visualize target point
        self.visualize_target_point()
    
    def find_target_path_point(self):
        """
        Find the target point on the path at lookahead distance
        Returns:
            target_idx: Index of the target path point
        """
        if self.path is None or len(self.path.poses) == 0:
            return 0
        
        # Start from the last target index for efficiency
        curr_idx = max(0, self.target_path_idx)
        
        # Find the nearest point
        min_dist = float('inf')
        nearest_idx = curr_idx
        
        for i in range(curr_idx, len(self.path.poses)):
            dx = self.path.poses[i].pose.position.x - self.x
            dy = self.path.poses[i].pose.position.y - self.y
            dist = math.sqrt(dx**2 + dy**2)
            
            if dist < min_dist:
                min_dist = dist
                nearest_idx = i
            
            # Break if we're getting further away
            if i > nearest_idx and dist > min_dist:
                break
        
        # Look ahead from nearest point by lookahead_distance
        for i in range(nearest_idx, len(self.path.poses)):
            if i + 1 >= len(self.path.poses):
                break
            
            dx = self.path.poses[i].pose.position.x - self.x
            dy = self.path.poses[i].pose.position.y - self.y
            dist = math.sqrt(dx**2 + dy**2)
            
            if dist >= self.lookahead_distance:
                return i
        
        # If lookahead point not found, return last valid index
        return len(self.path.poses) - 1
    
    def stanley_control(self):
        """
        Stanley control algorithm for path tracking
        Returns:
            steering_angle: The calculated steering angle [rad]
        
        # STUDENTS: IMPLEMENT YOUR STANLEY ALGORITHM HERE
        # This is where students will modify the code to implement their own Stanley controller
        """
        if self.path is None or self.target_path_idx >= len(self.path.poses):
            return 0.0
        
        # Get target point
        target_x = self.path.poses[self.target_path_idx].pose.position.x
        target_y = self.path.poses[self.target_path_idx].pose.position.y
        
        # Calculate path heading
        path_heading = 0.0
        if self.target_path_idx + 1 < len(self.path.poses):
            next_x = self.path.poses[self.target_path_idx + 1].pose.position.x
            next_y = self.path.poses[self.target_path_idx + 1].pose.position.y
            path_heading = math.atan2(next_y - target_y, next_x - target_x)
        else:
            # For the last point, use the heading from previous points
            prev_x = self.path.poses[self.target_path_idx - 1].pose.position.x
            prev_y = self.path.poses[self.target_path_idx - 1].pose.position.y
            path_heading = math.atan2(target_y - prev_y, target_x - prev_x)
        
        # Cross-track error
        # Project current position onto path segment
        front_x = self.x + self.wheelbase * math.cos(self.yaw)
        front_y = self.y + self.wheelbase * math.sin(self.yaw)
        
        # Vector from target to front axle
        dx = front_x - target_x
        dy = front_y - target_y
        
        # Calculate cross-track error (signed)
        cross_track_error = self.calculate_cte(target_x, target_y, path_heading, front_x, front_y)
        
        # Heading error
        heading_error = self.normalize_angle(path_heading - self.yaw)
        
        # Stanley steering control law
        # Heading control term
        heading_term = heading_error
        
        # Cross-track control term (non-linear feedback)
        if abs(self.v) > 0.1:  # When moving
            cte_term = math.atan(self.k * cross_track_error / (self.k_soft + self.v))
        else:
            cte_term = math.atan(self.k * cross_track_error / self.k_soft)
        
        # Combine both terms
        steering_angle = heading_term + cte_term
        
        # Limit steering angle
        steering_angle = max(-self.max_steer, min(self.max_steer, steering_angle))
        
        return steering_angle
    
    def calculate_cte(self, target_x, target_y, path_heading, front_x, front_y):
        """
        Calculate cross-track error
        Positive CTE means the vehicle is to the left of the path
        """
        # Vector from target to front axle
        dx = front_x - target_x
        dy = front_y - target_y
        
        # Rotate to path frame to get lateral error
        lateral_error = dx * math.sin(path_heading) - dy * math.cos(path_heading)
        
        return lateral_error
    
    def visualize_target_point(self):
        """Visualize the target path point for RVIZ2"""
        if self.path is None or self.target_path_idx >= len(self.path.poses):
            return
        
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "stanley_target"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        
        # Set the position
        marker.pose.position = self.path.poses[self.target_path_idx].pose.position
        marker.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        
        # Set the scale
        marker.scale.x = 0.3
        marker.scale.y = 0.3
        marker.scale.z = 0.3
        
        # Green target
        marker.color.a = 1.0
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        
        self.target_point_pub.publish(marker)
    
    def publish_drive_command(self, linear_velocity, steering_angle):
        """Publish drive command to the vehicle"""
        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = self.get_clock().now().to_msg()
        drive_msg.header.frame_id = "base_link"
        drive_msg.drive.speed = linear_velocity
        drive_msg.drive.steering_angle = steering_angle
        
        self.drive_pub.publish(drive_msg)
    
    def euler_from_quaternion(self, quaternion):
        """Convert quaternion to Euler angles (roll, pitch, yaw)"""
        x, y, z, w = quaternion
        
        # Roll (x-axis rotation)
        sinr_cosp = 2 * (w * x + y * z)
        cosr_cosp = 1 - 2 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)
        
        # Pitch (y-axis rotation)
        sinp = 2 * (w * y - z * x)
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi / 2, sinp)  # Use 90 degrees if out of range
        else:
            pitch = math.asin(sinp)
        
        # Yaw (z-axis rotation)
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        
        return roll, pitch, yaw
    
    def normalize_angle(self, angle):
        """Normalize an angle to [-pi, pi]"""
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle


def main(args=None):
    rclpy.init(args=args)
    
    stanley_controller = StanleyController()
    
    rclpy.spin(stanley_controller)
    
    # Destroy the node explicitly
    stanley_controller.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()