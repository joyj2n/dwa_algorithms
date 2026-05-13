#!/usr/bin/env python3

"""
Combined DWA and Stanley controller node for F1TENTH
This ROS2 node integrates the DWA local planner with Stanley path tracking controller.
"""

import os
import numpy as np
import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
import tf2_ros
from tf2_ros import TransformException
import time
from tf_transformations import euler_from_quaternion

from f1tenth_dwa_package.controller.algorithm.dwa_controller import DWAController
from f1tenth_dwa_package.controller.algorithm.stanley_controller import StanleyController


class DWAStanleyControllerNode(Node):
    """
    ROS2 Node for the combined DWA and Stanley controller for F1TENTH
    """
    
    def __init__(self):
        """Initialize the controller node"""
        super().__init__('dwa_stanley_controller')
        
        # Declare and get parameters
        self.declare_parameters()
        self.load_parameters()
        
        # Load global path from numpy file
        self.get_logger().info(f"Loading global path from {self.global_path_file}")
        self.global_path = self.load_global_path(self.global_path_file)
        
        # Initialize controllers
        self.dwa = DWAController(self.dwa_config)
        self.stanley = StanleyController(self.stanley_config)
        
        # Create transforms and publishers
        self.init_tf_buffer()
        self.create_publishers()
        
        # Create subscribers
        self.create_subscribers()
        
        # Control loop timer
        self.create_timer(0.1, self.control_loop)
        
        # Path visualization timer
        self.create_timer(1.0, self.visualize_global_path)
        
        # State variables
        self.current_pose = None
        self.current_yaw = None
        self.current_v = None
        self.current_steering = 0.0
        self.obstacles = []
        self.closest_wp_idx = 0
        
        self.get_logger().info("DWA-Stanley controller node initialized")
    
    def declare_parameters(self):
        """Declare ROS2 parameters"""
        self.declare_parameter('global_path_file', 'track_center.npy')
        
        # DWA parameters
        self.declare_parameter('look_ahead_point', 5)
        self.declare_parameter('max_speed_ms', 3.0)
        self.declare_parameter('min_speed_ms', 0.5)
        self.declare_parameter('max_accel_ms', 1.5)
        self.declare_parameter('max_steering_rad', 0.4189)
        self.declare_parameter('min_steering_rad', -0.4189)
        self.declare_parameter('max_steering_rate_rad', 1.0)
        self.declare_parameter('wheelbase', 0.3302)
        self.declare_parameter('num_speed_sample', 5)
        self.declare_parameter('num_steering_sample', 9)
        self.declare_parameter('predict_time', 1.5)
        self.declare_parameter('dt', 0.1)
        self.declare_parameter('weight_to_goal', 0.7)
        self.declare_parameter('weight_speed', 0.2)
        self.declare_parameter('weight_obstacle', 1.0)
        self.declare_parameter('steer_window_rad', 0.3)
        self.declare_parameter('velocity_window_ms', 1.0)
        self.declare_parameter('grid_size', 0.05)
        self.declare_parameter('grid_forward_range', 5.0)
        self.declare_parameter('grid_backward_range', 1.0)
        self.declare_parameter('grid_side_range', 2.0)
        self.declare_parameter('vehicle_width', 0.2032)
        self.declare_parameter('vehicle_length', 0.3302)
        self.declare_parameter('safety_radius', 0.3)
        
        # Stanley parameters
        self.declare_parameter('k_path', 1.0)
        self.declare_parameter('k_velocity', 0.5)
        self.declare_parameter('lookahead_distance', 1.0)
        self.declare_parameter('lookahead_time', 0.5)
        self.declare_parameter('steering_smoothing', 0.5)
        self.declare_parameter('speed_smoothing', 0.5)
        
        # Topic names
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('global_path_topic', '/global_path')
        self.declare_parameter('cmd_topic', '/drive')
        self.declare_parameter('candidates_topic', '/dwa/candidates')
        self.declare_parameter('best_trajectory_topic', '/dwa/best_trajectory')
        
        # Visualization parameters
        self.declare_parameter('publish_candidates', True)
    
    def load_parameters(self):
        """Load parameters from ROS2 parameter server"""
        # Global path file
        pkg_share_dir = os.path.join(
            os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
            'data'
        )
        self.global_path_file = os.path.join(
            pkg_share_dir, 
            self.get_parameter('global_path_file').value
        )
        
        # Topic names
        self.scan_topic = self.get_parameter('scan_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.global_path_topic = self.get_parameter('global_path_topic').value
        self.cmd_topic = self.get_parameter('cmd_topic').value
        self.candidates_topic = self.get_parameter('candidates_topic').value
        self.best_trajectory_topic = self.get_parameter('best_trajectory_topic').value
        
        # Visualization parameters
        self.publish_candidates = self.get_parameter('publish_candidates').value
        
        # DWA parameters
        self.dwa_config = {
            'look_ahead_point': self.get_parameter('look_ahead_point').value,
            'max_speed_ms': self.get_parameter('max_speed_ms').value,
            'min_speed_ms': self.get_parameter('min_speed_ms').value,
            'max_accel_ms': self.get_parameter('max_accel_ms').value,
            'max_steering_rad': self.get_parameter('max_steering_rad').value,
            'min_steering_rad': self.get_parameter('min_steering_rad').value,
            'max_steering_rate_rad': self.get_parameter('max_steering_rate_rad').value,
            'wheelbase': self.get_parameter('wheelbase').value,
            'num_speed_sample': self.get_parameter('num_speed_sample').value,
            'num_steering_sample': self.get_parameter('num_steering_sample').value,
            'predict_time': self.get_parameter('predict_time').value,
            'dt': self.get_parameter('dt').value,
            'weight_to_goal': self.get_parameter('weight_to_goal').value,
            'weight_speed': self.get_parameter('weight_speed').value,
            'weight_obstacle': self.get_parameter('weight_obstacle').value,
            'steer_window_rad': self.get_parameter('steer_window_rad').value,
            'velocity_window_ms': self.get_parameter('velocity_window_ms').value,
            'grid_size': self.get_parameter('grid_size').value,
            'grid_forward_range': self.get_parameter('grid_forward_range').value,
            'grid_backward_range': self.get_parameter('grid_backward_range').value,
            'grid_side_range': self.get_parameter('grid_side_range').value,
            'vehicle_width': self.get_parameter('vehicle_width').value,
            'vehicle_length': self.get_parameter('vehicle_length').value,
            'safety_radius': self.get_parameter('safety_radius').value
        }
        
        # Stanley parameters
        self.stanley_config = {
            'k_path': self.get_parameter('k_path').value,
            'k_velocity': self.get_parameter('k_velocity').value,
            'wheelbase': self.get_parameter('wheelbase').value,
            'max_steering': self.get_parameter('max_steering_rad').value,
            'min_steering': self.get_parameter('min_steering_rad').value,
            'max_steering_rate': self.get_parameter('max_steering_rate_rad').value,
            'lookahead_distance': self.get_parameter('lookahead_distance').value,
            'lookahead_time': self.get_parameter('lookahead_time').value,
            'steering_smoothing': self.get_parameter('steering_smoothing').value,
            'speed_smoothing': self.get_parameter('speed_smoothing').value
        }
    
    def init_tf_buffer(self):
        """Initialize TF buffer and listener"""
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
    
    def create_publishers(self):
        """Create ROS2 publishers"""
        # Command publisher
        self.drive_pub = self.create_publisher(
            AckermannDriveStamped,
            self.cmd_topic,
            10
        )
        
        # Global path publisher
        self.global_path_pub = self.create_publisher(
            Path,
            self.global_path_topic,
            10
        )
        
        # DWA trajectory visualization publishers
        self.candidates_pub = self.create_publisher(
            MarkerArray,
            self.candidates_topic,
            10
        )
        
        self.best_trajectory_pub = self.create_publisher(
            Marker,
            self.best_trajectory_topic,
            10
        )
    
    def create_subscribers(self):
        """Create ROS2 subscribers"""
        # Lidar scan subscriber
        self.scan_sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            10
        )
        
        # Odometry subscriber
        self.odom_sub = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            10
        )
    
    def load_global_path(self, filepath):
        """Load global path from a numpy file"""
        try:
            # Check if file exists
            if not os.path.exists(filepath):
                self.get_logger().error(f"Global path file not found: {filepath}")
                # Create a simple circular path as fallback
                self.get_logger().info("Creating a fallback circular path")
                t = np.linspace(0, 2*np.pi, 100)
                radius = 5.0
                x = radius * np.cos(t)
                y = radius * np.sin(t)
                return np.column_stack((x, y))
            
            # Load path
            global_path = np.load(filepath)
            self.get_logger().info(f"Loaded global path with {len(global_path)} points")
            return global_path
            
        except Exception as e:
            self.get_logger().error(f"Failed to load global path: {e}")
            # Create a simple circular path as fallback
            self.get_logger().info("Creating a fallback circular path")
            t = np.linspace(0, 2*np.pi, 100)
            radius = 5.0
            x = radius * np.cos(t)
            y = radius * np.sin(t)
            return np.column_stack((x, y))
    
    def scan_callback(self, msg):
        """Process lidar scan data"""
        # Convert scan to obstacle points in vehicle frame
        self.obstacles = self.scan_to_obstacles(msg)
    
    def odom_callback(self, msg):
        """Process odometry data"""
        # Extract position and orientation
        self.current_pose = [
            msg.pose.pose.position.x,
            msg.pose.pose.position.y
        ]
        
        # Extract yaw from quaternion
        q = msg.pose.pose.orientation
        _, _, self.current_yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        
        # Extract velocity
        self.current_v = np.hypot(
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y
        )
    
    def control_loop(self):
        """Main control loop for DWA-Stanley controller"""
        # Check if we have all required data
        if self.current_pose is None or self.current_yaw is None or self.current_v is None:
            self.get_logger().info("Waiting for odometry data...")
            return
        
        # Find closest waypoint on global path
        self.closest_wp_idx = self.stanley.find_closest_waypoint(
            self.current_pose[0],
            self.current_pose[1],
            self.global_path
        )
        
        # 1. Run DWA to get the best trajectory considering obstacles
        self.dwa.update(
            self.current_pose,
            self.current_yaw,
            self.current_v,
            self.current_steering,
            self.global_path,
            self.closest_wp_idx,
            self.obstacles
        )
        
        best_u, best_trajectory, all_trajectories = self.dwa.run_step()
        
        # 2. Run Stanley controller for path tracking
        self.stanley.update(
            self.current_pose,
            self.current_yaw,
            self.current_v,
            self.current_steering,
            self.global_path,
            self.closest_wp_idx
        )
        
        # Get target speed from DWA best trajectory's final velocity
        if len(best_trajectory) > 0:
            target_speed = best_trajectory[-1, 3]
        else:
            target_speed = self.dwa.max_speed_ms
        
        # Get steering command from Stanley
        steering, speed = self.stanley.run_step(target_speed)
        
        # Update current steering for next iteration
        self.current_steering = steering
        
        # Publish control commands
        self.publish_drive_command(steering, speed)
        
        # Publish visualizations
        if self.publish_candidates:
            self.visualize_trajectories(best_trajectory, all_trajectories)
    
    def scan_to_obstacles(self, scan_msg):
        """Convert laser scan to obstacle points in vehicle frame"""
        obstacles = []
        
        # Extract angles and ranges from scan
        angle_min = scan_msg.angle_min
        angle_increment = scan_msg.angle_increment
        ranges = scan_msg.ranges
        
        # Convert each valid range to a point
        for i, r in enumerate(ranges):
            # Skip invalid measurements
            if not np.isfinite(r) or r < scan_msg.range_min or r > scan_msg.range_max:
                continue
            
            # Calculate angle
            angle = angle_min + i * angle_increment
            
            # Convert to Cartesian coordinates in vehicle frame
            x = r * np.cos(angle)
            y = r * np.sin(angle)
            
            # Add to obstacles list
            obstacles.append([x, y])
        
        return obstacles
    
    def publish_drive_command(self, steering, speed):
        """Publish AckermannDriveStamped command"""
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.drive.steering_angle = steering
        msg.drive.speed = speed
        
        self.drive_pub.publish(msg)
    
    def visualize_global_path(self):
        """Publish global path for visualization"""
        if self.global_path is None:
            return
            
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = "map"
        
        for i in range(len(self.global_path)):
            pose = PoseStamped()
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.header.frame_id = "map"
            pose.pose.position.x = self.global_path[i, 0]
            pose.pose.position.y = self.global_path[i, 1]
            pose.pose.position.z = 0.0
            
            path_msg.poses.append(pose)
        
        self.global_path_pub.publish(path_msg)
    
    def visualize_trajectories(self, best_trajectory, all_trajectories):
        """Publish trajectories for visualization"""
        # Publish candidate trajectories
        candidates_msg = MarkerArray()
        
        # Create markers for all trajectories
        for i, (traj, cost) in enumerate(all_trajectories):
            marker = Marker()
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.header.frame_id = "base_link"
            marker.id = i
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.05  # Line width
            
            # Color based on cost (red=high cost, green=low cost)
            # Find min and max costs to normalize
            min_cost = min([c for _, c in all_trajectories])
            max_cost = max([c for _, c in all_trajectories])
            
            # Normalize cost to 0-1 range
            if max_cost > min_cost:
                normalized_cost = (cost - min_cost) / (max_cost - min_cost)
            else:
                normalized_cost = 0.5
            
            # Set color (green = low cost, red = high cost)
            color = ColorRGBA()
            color.r = normalized_cost
            color.g = 1.0 - normalized_cost
            color.b = 0.0
            color.a = 0.5
            marker.color = color
            
            # Add points to the line strip
            for j in range(len(traj)):
                p = Point()
                p.x = traj[j, 0]
                p.y = traj[j, 1]
                p.z = 0.0
                marker.points.append(p)
            
            candidates_msg.markers.append(marker)
        
        # Publish candidates
        self.candidates_pub.publish(candidates_msg)
        
        # Publish best trajectory with different color and thickness
        if len(best_trajectory) > 0:
            best_marker = Marker()
            best_marker.header.stamp = self.get_clock().now().to_msg()
            best_marker.header.frame_id = "base_link"
            best_marker.id = 0
            best_marker.type = Marker.LINE_STRIP
            best_marker.action = Marker.ADD
            best_marker.scale.x = 0.1  # Thicker line
            
            # Blue color for best trajectory
            best_marker.color.r = 0.0
            best_marker.color.g = 0.0
            best_marker.color.b = 1.0
            best_marker.color.a = 1.0
            
            # Add points to the line strip
            for i in range(len(best_trajectory)):
                p = Point()
                p.x = best_trajectory[i, 0]
                p.y = best_trajectory[i, 1]
                p.z = 0.0
                best_marker.points.append(p)
            
            # Publish best trajectory
            self.best_trajectory_pub.publish(best_marker)


def main(args=None):
    rclpy.init(args=args)
    node = DWAStanleyControllerNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main() 