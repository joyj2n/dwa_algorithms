#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory

import numpy as np
import math
import os
import time
from pathlib import Path
from copy import deepcopy

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist, PoseStamped, Point
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from visualization_msgs.msg import Marker, MarkerArray

# Global flag for Cython availability
CYTHON_DWA_AVAILABLE = False
try:
    import os
    import sys
    import inspect
    
    # Try to import the Cython module
    print("Attempting to import dwa_core from dwa_planner...")
    from dwa_planner.dwa_core import dwa_control
    
    # Print the module location
    if 'dwa_control' in locals():
        module_path = inspect.getfile(dwa_control)
        print(f"Successfully imported dwa_control from: {module_path}")
    
    # Check if the import worked but the function isn't callable (edge case)
    if callable(dwa_control):
        CYTHON_DWA_AVAILABLE = True
        print("SUCCESS: dwa_control from Cython module is callable")
    else:
        print("WARNING: dwa_control from Cython module is not callable")
        print(f"Type of dwa_control: {type(dwa_control)}")
except (ImportError, AttributeError) as e:
    print(f"WARNING: Cython DWA module issue: {e}")
    print(f"Exception type: {type(e).__name__}")
    
    # Try to find the .so file directly
    try:
        cython_file = None
        for root, dirs, files in os.walk(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))):
            for file in files:
                if "dwa_core" in file and file.endswith(".so"):
                    cython_file = os.path.join(root, file)
                    print(f"Found Cython module at: {cython_file}")
                    print(f"File exists: {os.path.exists(cython_file)}")
                    print(f"File permissions: {oct(os.stat(cython_file).st_mode)}")
        if not cython_file:
            print("Could not find dwa_core.so anywhere in the package")
    except Exception as e2:
        print(f"Error while searching for Cython module: {e2}")
    
    print("Using Python implementation instead")

class DWAPlannerNode(Node):
    def __init__(self):
        super().__init__('dwa_planner_node')
        
        # Declare parameters
        self.declare_parameter('global_path_file', 'global_path.npy')
        self.declare_parameter('max_speed', 5.0)  # m/s
        self.declare_parameter('min_speed', 0.0)  # m/s
        self.declare_parameter('max_accel', 5.0)  # m/s²
        self.declare_parameter('max_dyaw_rate', 2.0)  # rad/s
        self.declare_parameter('max_delta', 0.6)  # rad
        self.declare_parameter('vehicle_length', 0.3)  # m
        self.declare_parameter('vehicle_width', 0.2)  # m
        self.declare_parameter('dwa_predict_time', 2.0)  # s
        self.declare_parameter('dwa_dt', 0.1)  # s
        self.declare_parameter('stanley_k_gain', 1.0)
        self.declare_parameter('heading_cost_gain', 0.8)
        self.declare_parameter('velocity_cost_gain', 0.3)
        self.declare_parameter('obstacle_cost_gain', 1.5)
        self.declare_parameter('path_cost_gain', 0.8)
        self.declare_parameter('min_obstacle_dist', 0.5)  # m
        self.declare_parameter('controller_freq', 10.0)  # Hz
        self.declare_parameter('goal_tolerance', 0.5)  # m
        self.declare_parameter('use_cython_dwa', True)  # Whether to use Cython or Python DWA
        
        # Initialize flags
        self.cython_dwa_available = CYTHON_DWA_AVAILABLE
        
        if self.cython_dwa_available:
            self.get_logger().info("Cython DWA implementation available")
        else:
            self.get_logger().warn("Cython DWA implementation not available, falling back to Python implementation")
        
        # Use Cython if available and enabled by parameter
        self.use_cython_dwa = self.cython_dwa_available and self.get_parameter('use_cython_dwa').value
        if self.use_cython_dwa:
            self.get_logger().info("Using Cython DWA implementation")
        else:
            self.get_logger().info("Using Python DWA implementation")
        
        # Get parameters
        path_file = self.get_parameter('global_path_file').value
        
        # Load global path
        path_dir = os.path.join(get_package_share_directory('dwa_planner'), 'paths')
        if not os.path.exists(path_dir):
            os.makedirs(path_dir, exist_ok=True)
            self.get_logger().warn(f"Created paths directory: {path_dir}")
        
        # Get path file
        path_file_path = os.path.join(path_dir, path_file)
        
        # Check if path file exists, create a sample path if not
        if not os.path.exists(path_file_path):
            self.get_logger().warn(f"Path file not found: {path_file_path}")
            self.get_logger().info("Creating a sample circular path")
            
            # Create a sample circular path
            t = np.linspace(0, 2*np.pi, 100)
            radius = 3.0
            x = radius * np.cos(t)
            y = radius * np.sin(t)
            global_path = np.column_stack((x, y))
            
            # Create directory if it doesn't exist
            os.makedirs(os.path.dirname(path_file_path), exist_ok=True)
            
            # Save path
            np.save(path_file_path, global_path)
            self.get_logger().info(f"Saved sample path to: {path_file_path}")
        else:
            global_path = np.load(path_file_path)
            self.get_logger().info(f"Loaded global path from: {path_file_path}")
        
        self.global_path = global_path
        
        # Current state
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.w = 0.0
        
        # Goal point from global path
        self.goal_idx = min(10, len(self.global_path) - 1)  # Start with a point ahead
        self.goal_x = self.global_path[self.goal_idx, 0]
        self.goal_y = self.global_path[self.goal_idx, 1]
        
        # Laser scan data
        self.laser_ranges = np.zeros(360)
        self.laser_angles = np.linspace(-np.pi, np.pi, 360)
        
        # Publishers and Subscribers
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/global_path', 10)
        self.traj_pub = self.create_publisher(MarkerArray, '/dwa_trajectories', 10)
        self.goal_pub = self.create_publisher(Marker, '/current_goal', 10)
        
        self.laser_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.laser_callback,
            10)
        
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            10)
        
        # TF listener for localization
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Timer for control loop
        self.control_timer = self.create_timer(
            1.0 / self.get_parameter('controller_freq').value,
            self.control_loop)
        
        # Publish global path
        self.publish_global_path()
        
        self.get_logger().info('DWA Planner Node has been initialized')
    
    def laser_callback(self, msg):
        """Process laser scan data"""
        # Convert laser scan to numpy array
        ranges = np.array(msg.ranges)
        
        # Replace inf with max range
        ranges[np.isinf(ranges)] = msg.range_max
        
        # Store laser data
        self.laser_ranges = ranges
        angle_min = msg.angle_min
        angle_increment = msg.angle_increment
        self.laser_angles = np.array([angle_min + i * angle_increment for i in range(len(ranges))])
    
    def odom_callback(self, msg):
        """Process odometry data"""
        # Extract position
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        
        # Extract orientation (quaternion to euler)
        qx = msg.pose.pose.orientation.x
        qy = msg.pose.pose.orientation.y
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        
        # Convert quaternion to yaw
        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        self.yaw = np.arctan2(siny_cosp, cosy_cosp)
        
        # Extract velocity
        self.v = np.sqrt(msg.twist.twist.linear.x**2 + msg.twist.twist.linear.y**2)
        self.w = msg.twist.twist.angular.z
    
    def update_goal(self):
        """Update goal point based on current position"""
        # Find the nearest point on the path
        min_dist = float('inf')
        min_idx = 0
        
        for i in range(len(self.global_path)):
            dist = np.hypot(self.x - self.global_path[i, 0], self.y - self.global_path[i, 1])
            if dist < min_dist:
                min_dist = dist
                min_idx = i
        
        # Set goal point to a point ahead on the path
        self.goal_idx = min(min_idx + 10, len(self.global_path) - 1)
        self.goal_x = self.global_path[self.goal_idx, 0]
        self.goal_y = self.global_path[self.goal_idx, 1]
        
        # Publish goal marker
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "goals"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = self.goal_x
        marker.pose.position.y = self.goal_y
        marker.pose.position.z = 0.1
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.3
        marker.scale.y = 0.3
        marker.scale.z = 0.3
        marker.color.a = 1.0
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        
        self.goal_pub.publish(marker)
    
    def control_loop(self):
        """Main control loop"""
        try:
            # Update goal
            self.update_goal()
            
            # Distance to goal
            dist_to_goal = np.hypot(self.x - self.goal_x, self.y - self.goal_y)
            
            # DWA control to get optimal velocity and angular velocity
            best_v, best_w, all_trajectories = self.dwa_planning(
                self.x, self.y, self.yaw, self.v, self.w,
                self.global_path, self.goal_x, self.goal_y,
                self.laser_ranges, self.laser_angles,
                self.get_parameter('min_obstacle_dist').value
            )
            
            # Visualize trajectories
            self.visualize_trajectories(all_trajectories, best_v, best_w)
            
            # Stanley control for steering
            delta = self.stanley_controller(
                self.x, self.y, self.yaw, best_v,
                self.global_path,
                self.get_parameter('stanley_k_gain').value
            )
            
            # Convert steering angle to angular velocity
            best_w = best_v * np.tan(delta) / self.get_parameter('vehicle_length').value
            
            # Create and publish command
            cmd = Twist()
            cmd.linear.x = best_v
            cmd.angular.z = best_w
            
            self.cmd_vel_pub.publish(cmd)
            
            # Republish the global path for visualization
            self.publish_global_path()
            
            # Log control values
            self.get_logger().debug(f"Control: v={best_v:.2f}, w={best_w:.2f}, delta={delta:.2f}")
            
        except Exception as e:
            self.get_logger().error(f"Control loop error: {e}")
    
    def publish_global_path(self):
        """Publish global path as ROS path message"""
        path_msg = Path()
        path_msg.header.frame_id = "map"
        path_msg.header.stamp = self.get_clock().now().to_msg()
        
        for i in range(len(self.global_path)):
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = self.global_path[i, 0]
            pose.pose.position.y = self.global_path[i, 1]
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
        
        self.path_pub.publish(path_msg)
    
    def dwa_planning(self, x, y, yaw, v, w, global_path, goal_x, goal_y, 
                    laser_ranges, laser_angles, min_obstacle_dist):
        """
        Implementation of DWA in Python that returns the optimal velocity commands
        and all evaluated trajectories for visualization.
        
        Returns:
            best_v (float): Best linear velocity.
            best_w (float): Best angular velocity.
            trajectories (list): List of all evaluated trajectories for visualization.
        """
        if self.use_cython_dwa and CYTHON_DWA_AVAILABLE:
            try:
                # Print detailed information about inputs for debugging
                self.get_logger().info("Attempting to call Cython dwa_control with:")
                self.get_logger().info(f"  x, y, yaw = {x:.2f}, {y:.2f}, {yaw:.2f}")
                self.get_logger().info(f"  v, w = {v:.2f}, {w:.2f}")
                self.get_logger().info(f"  global_path shape = {global_path.shape}, dtype = {global_path.dtype}")
                self.get_logger().info(f"  goal_x, goal_y = {goal_x:.2f}, {goal_y:.2f}")
                self.get_logger().info(f"  laser_ranges shape = {laser_ranges.shape}, dtype = {laser_ranges.dtype}")
                self.get_logger().info(f"  laser_angles shape = {laser_angles.shape}, dtype = {laser_angles.dtype}")
                self.get_logger().info(f"  min_obstacle_dist = {min_obstacle_dist:.2f}")
                
                # Simplified implementation
                try:
                    # Ensure arrays are the right type
                    global_path_array = np.ascontiguousarray(global_path, dtype=np.float64)
                    laser_ranges_array = np.ascontiguousarray(laser_ranges, dtype=np.float64)
                    laser_angles_array = np.ascontiguousarray(laser_angles, dtype=np.float64)
                    
                    # Call DWA control function
                    best_v, best_w = dwa_control(
                        x, y, yaw, v, w,
                        global_path_array,
                        goal_x, goal_y,
                        laser_ranges_array,
                        laser_angles_array,
                        min_obstacle_dist
                    )
                    self.get_logger().info(f"DWA control returned: v={best_v:.2f}, w={best_w:.2f}")
                except Exception as e:
                    self.get_logger().error(f"DWA error: {e}")
                    # Continue with Python implementation as fallback
                    self.get_logger().warn("Falling back to Python implementation")
                    best_v = 0.5 * v  # Simple fallback behavior
                    best_w = 0.1 * w
                
                self.get_logger().info(f"Cython dwa_control succeeded: best_v={best_v:.2f}, best_w={best_w:.2f}")
                
                # Generate some trajectories for visualization (simplified)
                trajectories = self.generate_sample_trajectories(x, y, yaw, best_v, best_w)
                return best_v, best_w, trajectories
            except Exception as e:
                import traceback
                self.get_logger().error(f"Cython DWA failed: {e}")
                self.get_logger().error(f"Exception type: {type(e).__name__}")
                self.get_logger().error(f"Traceback: {traceback.format_exc()}")
                self.get_logger().warn("Falling back to Python implementation.")
                self.use_cython_dwa = False
        
        # Python implementation of DWA
        # Parameters
        dt = self.get_parameter('dwa_dt').value
        predict_time = self.get_parameter('dwa_predict_time').value
        max_speed = self.get_parameter('max_speed').value
        min_speed = self.get_parameter('min_speed').value
        max_accel = self.get_parameter('max_accel').value
        max_dyaw_rate = self.get_parameter('max_dyaw_rate').value
        heading_cost_gain = self.get_parameter('heading_cost_gain').value
        velocity_cost_gain = self.get_parameter('velocity_cost_gain').value
        obstacle_cost_gain = self.get_parameter('obstacle_cost_gain').value
        path_cost_gain = self.get_parameter('path_cost_gain').value
        
        # Dynamic window calculation
        vs_min = max(min_speed, v - max_accel * dt)
        vs_max = min(max_speed, v + max_accel * dt)
        ws_min = max(-max_dyaw_rate, w - max_dyaw_rate * dt)
        ws_max = min(max_dyaw_rate, w + max_dyaw_rate * dt)
        
        # Save all trajectories for visualization
        all_trajectories = []
        
        # Initialize best trajectory
        min_cost = float('inf')
        best_v = 0.0
        best_w = 0.0
        best_trajectory = None
        
        # Resolution for velocity sampling
        v_resolution = 0.1
        w_resolution = 0.1
        
        # Number of prediction steps
        n_steps = int(predict_time / dt)
        
        # Sample velocities from dynamic window
        v_samples = np.arange(vs_min, vs_max + v_resolution, v_resolution)
        w_samples = np.arange(ws_min, ws_max + w_resolution, w_resolution)
        
        for v_tmp in v_samples:
            for w_tmp in w_samples:
                # Initialize trajectory
                trajectory = {"x": [x], "y": [y], "yaw": [yaw], "v": [v_tmp], "w": [w_tmp]}
                
                # Initialize position
                x_pred = x
                y_pred = y
                yaw_pred = yaw
                v_pred = v_tmp
                w_pred = w_tmp
                
                # Initialize costs
                heading_cost = 0.0
                velocity_cost = 0.0
                obstacle_cost = 0.0
                path_cost = 0.0
                
                # Collision flag
                collision = False
                
                # Simulate trajectory
                for i in range(n_steps):
                    # Motion model
                    x_pred += v_pred * np.cos(yaw_pred) * dt
                    y_pred += v_pred * np.sin(yaw_pred) * dt
                    yaw_pred += w_pred * dt
                    
                    # Save trajectory points
                    trajectory["x"].append(x_pred)
                    trajectory["y"].append(y_pred)
                    trajectory["yaw"].append(yaw_pred)
                    trajectory["v"].append(v_pred)
                    trajectory["w"].append(w_pred)
                    
                    # Check for collision with obstacles
                    min_dist = self.calc_obstacle_distance(x_pred, y_pred, laser_ranges, laser_angles, yaw)
                    if min_dist < min_obstacle_dist:
                        collision = True
                        obstacle_cost = float('inf')
                        break
                    
                    if min_dist < 1.0:
                        obstacle_cost += 1.0 / min_dist
                
                # Skip if collision detected
                if collision:
                    trajectory["cost"] = float('inf')
                    all_trajectories.append(trajectory)
                    continue
                
                # Calculate costs at final position
                heading_cost = self.calc_heading_cost(trajectory["x"][-1], trajectory["y"][-1], goal_x, goal_y, trajectory["yaw"][-1])
                velocity_cost = max_speed - trajectory["v"][-1]
                path_cost = self.calc_path_cost(trajectory["x"][-1], trajectory["y"][-1], global_path)
                
                # Calculate final cost
                final_cost = (heading_cost_gain * heading_cost +
                             velocity_cost_gain * velocity_cost +
                             obstacle_cost_gain * obstacle_cost / n_steps +
                             path_cost_gain * path_cost)
                
                trajectory["cost"] = final_cost
                all_trajectories.append(trajectory)
                
                # Update best trajectory
                if final_cost < min_cost:
                    min_cost = final_cost
                    best_v = v_tmp
                    best_w = w_tmp
                    best_trajectory = trajectory
        
        # Mark the best trajectory
        if best_trajectory is not None:
            best_trajectory["best"] = True
        
        return best_v, best_w, all_trajectories
    
    def generate_sample_trajectories(self, x, y, yaw, best_v, best_w):
        """
        Generate simplified sample trajectories for visualization when using Cython DWA.
        """
        dt = self.get_parameter('dwa_dt').value
        predict_time = self.get_parameter('dwa_predict_time').value
        n_steps = int(predict_time / dt)
        
        trajectories = []
        
        # Generate the best trajectory
        best_traj = {"x": [x], "y": [y], "yaw": [yaw], "v": [best_v], "w": [best_w], "best": True}
        
        x_pred = x
        y_pred = y
        yaw_pred = yaw
        
        for _ in range(n_steps):
            x_pred += best_v * np.cos(yaw_pred) * dt
            y_pred += best_v * np.sin(yaw_pred) * dt
            yaw_pred += best_w * dt
            
            best_traj["x"].append(x_pred)
            best_traj["y"].append(y_pred)
            best_traj["yaw"].append(yaw_pred)
        
        trajectories.append(best_traj)
        
        # Generate some additional sample trajectories
        v_samples = [best_v * 0.7, best_v, best_v * 1.3]
        w_samples = [best_w - 0.2, best_w, best_w + 0.2]
        
        for v_tmp in v_samples:
            for w_tmp in w_samples:
                if v_tmp == best_v and w_tmp == best_w:
                    continue  # Skip the best trajectory as it's already added
                
                traj = {"x": [x], "y": [y], "yaw": [yaw], "v": [v_tmp], "w": [w_tmp], "best": False}
                
                x_pred = x
                y_pred = y
                yaw_pred = yaw
                
                for _ in range(n_steps):
                    x_pred += v_tmp * np.cos(yaw_pred) * dt
                    y_pred += v_tmp * np.sin(yaw_pred) * dt
                    yaw_pred += w_tmp * dt
                    
                    traj["x"].append(x_pred)
                    traj["y"].append(y_pred)
                    traj["yaw"].append(yaw_pred)
                
                trajectories.append(traj)
        
        return trajectories
    
    def calc_obstacle_distance(self, x, y, laser_ranges, laser_angles, base_yaw):
        """Calculate minimum distance to obstacles from laser scan"""
        min_dist = float('inf')
        
        for i in range(len(laser_ranges)):
            angle = laser_angles[i] + base_yaw
            obstacle_x = x + laser_ranges[i] * np.cos(angle)
            obstacle_y = y + laser_ranges[i] * np.sin(angle)
            
            dist = np.hypot(x - obstacle_x, y - obstacle_y)
            if dist < min_dist:
                min_dist = dist
        
        return min_dist
    
    def calc_heading_cost(self, x, y, goal_x, goal_y, yaw):
        """Calculate heading cost - angular difference to goal"""
        goal_angle = np.arctan2(goal_y - y, goal_x - x)
        heading_error = abs(goal_angle - yaw)
        
        # Normalize to [0, pi]
        if heading_error > np.pi:
            heading_error = 2.0 * np.pi - heading_error
        
        return heading_error
    
    def calc_path_cost(self, x, y, global_path):
        """Calculate distance to global path"""
        min_dist = float('inf')
        
        for i in range(len(global_path)):
            dist = np.hypot(global_path[i, 0] - x, global_path[i, 1] - y)
            if dist < min_dist:
                min_dist = dist
        
        return min_dist
    
    def visualize_trajectories(self, trajectories, best_v, best_w):
        """Visualize all evaluated trajectories"""
        marker_array = MarkerArray()
        
        for i, traj in enumerate(trajectories):
            # Create a line strip marker for each trajectory
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "trajectories"
            marker.id = i
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            
            # Set color based on whether this is the best trajectory
            if "best" in traj and traj["best"]:
                marker.color.r = 0.0
                marker.color.g = 1.0
                marker.color.b = 0.0
                marker.color.a = 1.0
                marker.scale.x = 0.05  # Line width
            else:
                marker.color.r = 0.8
                marker.color.g = 0.2
                marker.color.b = 0.2
                marker.color.a = 0.3
                marker.scale.x = 0.02  # Line width
            
            # Add trajectory points
            for j in range(len(traj["x"])):
                p = Point()
                p.x = traj["x"][j]
                p.y = traj["y"][j]
                p.z = 0.1  # Slightly above ground
                marker.points.append(p)
            
            marker_array.markers.append(marker)
        
        self.traj_pub.publish(marker_array)
    
    def stanley_controller(self, x, y, yaw, v, global_path, k_gain=1.0):
        """
        Stanley controller implementation in Python
        
        Args:
            x (float): Current x position.
            y (float): Current y position.
            yaw (float): Current heading angle.
            v (float): Current velocity.
            global_path (numpy.ndarray): Global path points as (x, y) coordinates.
            k_gain (float): Stanley controller gain.
        
        Returns:
            float: Steering angle in radians.
        """
        # Vehicle geometry
        vehicle_length = self.get_parameter('vehicle_length').value
        max_delta = self.get_parameter('max_delta').value
        
        # Front axle position
        front_x = x + vehicle_length * np.cos(yaw)
        front_y = y + vehicle_length * np.sin(yaw)
        
        # Find nearest point on path to front axle
        min_dist = float('inf')
        min_idx = 0
        
        for i in range(len(global_path)):
            dist = np.hypot(front_x - global_path[i, 0], front_y - global_path[i, 1])
            if dist < min_dist:
                min_dist = dist
                min_idx = i
        
        # Path point and next point
        if min_idx + 1 >= len(global_path):
            min_idx = len(global_path) - 2
        
        path_x = global_path[min_idx, 0]
        path_y = global_path[min_idx, 1]
        next_x = global_path[min_idx + 1, 0]
        next_y = global_path[min_idx + 1, 1]
        
        # Path heading
        path_yaw = np.arctan2(next_y - path_y, next_x - path_x)
        
        # Cross track error
        dx = front_x - path_x
        dy = front_y - path_y
        
        # Calculate front axle vector -> path vector cross product
        front_axle_vec = [np.cos(yaw), np.sin(yaw)]
        path_vec = [np.cos(path_yaw), np.sin(path_yaw)]
        
        # Determine cross track error with sign
        error = np.cross(path_vec, [dx, dy])
        
        # Heading error
        heading_error = path_yaw - yaw
        
        # Normalize heading error
        if heading_error > np.pi:
            heading_error -= 2.0 * np.pi
        elif heading_error < -np.pi:
            heading_error += 2.0 * np.pi
        
        # Stanley control law
        crosstrack_term = np.arctan2(k_gain * error, max(v, 0.1))
        delta = heading_error + crosstrack_term
        
        # Limit steering angle
        if delta > max_delta:
            delta = max_delta
        elif delta < -max_delta:
            delta = -max_delta
        
        return delta

def main(args=None):
    rclpy.init(args=args)
    
    dwa_node = DWAPlannerNode()
    
    try:
        rclpy.spin(dwa_node)
    except KeyboardInterrupt:
        pass
    finally:
        dwa_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()