#!/usr/bin/env python3

# Copyright (c) 2024 System Dynamics Lab (SDL) at Pusan National University
# , South Korea (PNU)
# SDL Homepage, see <https://sites.google.com/view/sysdyn/home?authuser=0>
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.
# 
# Professor : Seunghun Baek
# Authors   : Jaewoon Lee (M.S student at SDL), email: jaewoon99@pusan.ac.kr
#             Jaewon Lee  (M.S student at SDL), email: risiowon@pusan.ac.kr

"""
F1TENTH Real-time DWA Controller Node
Optimized for Jetson Orin Nano platform
"""

import os
import sys
import time
import threading
import signal
import traceback
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Path
from std_msgs.msg import Float32, Float32MultiArray
from visualization_msgs.msg import Marker, MarkerArray
import yaml

# Import optimized DWA implementation
try:
    from dwa_algorithm import F1TENTHRealtimeDWA, USE_REALTIME_DWA
    if not USE_REALTIME_DWA:
        print("WARNING: Optimized real-time DWA not available. Using standard DWA.")
        from dwa_algorithm import DWAController
except ImportError:
    print("WARNING: Could not import real-time DWA. Using standard DWA.")
    USE_REALTIME_DWA = False
    from dwa_algorithm import DWAController

# Global variables
RUNNING = True

def signal_handler(sig, frame):
    """Handle Ctrl+C signal for clean shutdown"""
    global RUNNING
    print("Ctrl+C detected, shutting down...")
    RUNNING = False

# Register signal handler
signal.signal(signal.SIGINT, signal_handler)


class F1TENTHRealtimeDWANode(Node):
    """
    ROS2 Node for F1TENTH Real-time DWA Controller
    Optimized for Jetson Orin Nano
    """
    def __init__(self):
        """Initialize the node"""
        super().__init__('f1tenth_realtime_dwa_node')
        
        # Load parameters from YAML
        self.config_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'config/dwa_params.yaml')
        self.config = self.load_config()
        
        # Create callback groups for RT performance
        self.laser_callback_group = MutuallyExclusiveCallbackGroup()
        self.timer_callback_group = MutuallyExclusiveCallbackGroup()
        self.odom_callback_group = MutuallyExclusiveCallbackGroup()
        
        # QoS profiles for sensors
        self.sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Create publishers and subscribers
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/global_path', 10)
        self.traj_pub = self.create_publisher(Path, '/trajectory', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/dwa_markers', 10)
        self.stats_pub = self.create_publisher(Float32MultiArray, '/dwa_stats', 10)
        
        # Initialize subscribers
        self.laser_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 
            qos_profile=self.sensor_qos,
            callback_group=self.laser_callback_group
        )
        
        self.pose_sub = self.create_subscription(
            PoseStamped, '/gt_pose', self.pose_callback,
            qos_profile=self.sensor_qos,
            callback_group=self.odom_callback_group
        )
        
        # Create timers for control and performance monitoring
        self.control_timer = self.create_timer(
            0.02,  # 50 Hz control loop
            self.control_callback,
            callback_group=self.timer_callback_group
        )
        
        self.stats_timer = self.create_timer(
            1.0,  # 1 Hz statistics logging
            self.publish_stats,
            callback_group=self.timer_callback_group
        )
        
        self.marker_timer = self.create_timer(
            0.1,  # 10 Hz visualization
            self.publish_markers,
            callback_group=self.timer_callback_group
        )
        
        # Initialize DWA controller
        if USE_REALTIME_DWA:
            self.get_logger().info("Using real-time optimized DWA implementation")
            self.dwa = F1TENTHRealtimeDWA(self.config.get('dwa', {}))
        else:
            self.get_logger().warn("Using standard DWA implementation")
            self.dwa = DWAController(**self.config.get('dwa', {}))
        
        # Initialize state variables
        self.current_pose = np.array([0.0, 0.0, 0.0, 0.0])  # x, y, yaw, v
        self.goal_position = None
        self.global_path = None
        self.current_scan = None
        self.current_angle_min = -np.pi
        self.current_angle_increment = np.pi / 180.0
        
        # Control and timing variables
        self.last_control_time = time.time()
        self.last_scan_time = 0.0
        self.last_pose_time = 0.0
        self.last_control_v = 0.0
        self.last_control_w = 0.0
        
        # Path tracking variables
        self.current_goal_idx = 0
        self.goal_threshold = 0.5  # meters
        
        # Status tracking
        self.scan_count = 0
        self.control_count = 0
        self.path_published = False
        
        # Threading lock
        self.lock = threading.Lock()
        
        # Welcome message
        self.get_logger().info("F1TENTH Real-time DWA Controller Node initialized")
        self.get_logger().info(f"Configuration loaded from {self.config_path}")
        
        # Initialize empty global path (will be loaded from file)
        self.load_path_from_file()
    
    def load_config(self):
        """Load configuration from YAML file"""
        try:
            with open(self.config_path, 'r') as f:
                return yaml.safe_load(f)
        except Exception as e:
            print(f"Error loading config: {e}")
            return {
                'dwa': {
                    'max_speed': 2.0,
                    'min_speed': 0.0,
                    'max_accel': 1.0,
                    'max_yawrate': 1.0,
                    'dt': 0.1,
                    'predict_time': 1.5,
                }
            }
    
    def load_path_from_file(self):
        """Load global path from NPY file"""
        # Default path (empty)
        self.global_path = np.array([[0.0, 0.0]])
        self.path_published = False
        
        # Check command line arguments for path file
        if len(sys.argv) > 1:
            path_file = sys.argv[1]
            try:
                # Load path from file
                self.get_logger().info(f"Loading path from {path_file}")
                self.global_path = np.load(path_file)
                self.path_published = False
                self.current_goal_idx = 0
                
                # Set initial goal to first point in path
                self.update_goal()
                
                # Log success
                self.get_logger().info(f"Loaded path with {len(self.global_path)} waypoints")
            except Exception as e:
                self.get_logger().error(f"Error loading path: {e}")
                traceback.print_exc()
    
    def update_goal(self):
        """Update goal to next point in global path"""
        if self.global_path is None or len(self.global_path) == 0:
            return
        
        with self.lock:
            # Get current position
            x, y = self.current_pose[0], self.current_pose[1]
            
            # Find closest point in path ahead of vehicle
            min_dist = float('inf')
            min_idx = self.current_goal_idx
            lookahead = max(5, int(min(20, self.current_pose[3] * 10)))  # Adaptive lookahead
            
            # Search for best goal point
            for i in range(self.current_goal_idx, min(self.current_goal_idx + lookahead, len(self.global_path))):
                dist = np.hypot(self.global_path[i, 0] - x, self.global_path[i, 1] - y)
                if dist < min_dist:
                    min_dist = dist
                    min_idx = i
            
            # Set goal index to closest point + lookahead
            self.current_goal_idx = min(min_idx + 5, len(self.global_path) - 1)
            
            # Get goal position
            self.goal_position = self.global_path[self.current_goal_idx]
            
            # Set goal in DWA controller
            self.dwa.set_goal(self.goal_position)
    
    def scan_callback(self, msg):
        """Process laser scan data"""
        # Measure callback timing
        start_time = time.time()
        self.scan_count += 1
        
        # Ensure ranges are valid and finite
        scan_ranges = np.array(msg.ranges, dtype=np.float32)
        scan_ranges[~np.isfinite(scan_ranges)] = msg.range_max
        
        # Store scan for visualization
        self.current_scan = scan_ranges
        self.current_angle_min = msg.angle_min
        self.current_angle_increment = msg.angle_increment
        
        # Update DWA collision checker
        if USE_REALTIME_DWA:
            self.dwa.update_from_laserscan(scan_ranges, msg.angle_min, msg.angle_increment)
        
        # Update scan time
        self.last_scan_time = time.time()
        
        # Log scan processing time periodically
        if self.scan_count % 100 == 0:
            self.get_logger().debug(f"Scan processing time: {(time.time() - start_time)*1000:.2f}ms")
    
    def pose_callback(self, msg):
        """Process pose updates"""
        # Extract position
        x = msg.pose.position.x
        y = msg.pose.position.y
        
        # Extract orientation
        q = msg.pose.orientation
        yaw = np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        
        # Calculate velocity (simple differentiation)
        dt = time.time() - self.last_pose_time
        if dt > 0:
            # Calculate change in position
            dx = x - self.current_pose[0]
            dy = y - self.current_pose[1]
            
            # Calculate velocity
            v = np.hypot(dx, dy) / dt
            
            # Apply low-pass filter to velocity
            v = 0.7 * self.current_pose[3] + 0.3 * v if self.current_pose[3] > 0 else v
        else:
            v = self.current_pose[3]
        
        # Update state
        with self.lock:
            self.current_pose = np.array([x, y, yaw, v])
            
            # Update DWA controller state
            if USE_REALTIME_DWA:
                self.dwa.update_state(self.current_pose)
        
        # Update goal
        self.update_goal()
        
        # Update pose time
        self.last_pose_time = time.time()
        
        # Publish global path if not published yet
        if not self.path_published and self.global_path is not None:
            self.publish_global_path()
    
    def control_callback(self):
        """Calculate and publish control commands"""
        if not RUNNING:
            return
        
        # Measure control timing
        start_time = time.time()
        
        # Check if we have received sensor data
        if self.current_scan is None or time.time() - self.last_scan_time > 0.5:
            self.get_logger().warn("No recent scan data")
            self.publish_stop_command()
            return
        
        # Check if goal is set
        if self.goal_position is None:
            self.get_logger().warn("No goal set")
            self.publish_stop_command()
            return
        
        # Trigger DWA calculation
        if USE_REALTIME_DWA:
            calculation_started = self.dwa.calculate_control()
            if not calculation_started:
                # DWA calculation not started, use old control
                return
            
            # Get control (this will return the most recent result)
            u = self.dwa.get_control()
        else:
            # Use standard DWA implementation
            u = self.dwa.compute_control(self.current_pose, self.goal_position, 
                                        self.current_scan, self.current_angle_min, 
                                        self.current_angle_increment)
        
        # Extract velocity and angular velocity
        v, w = u
        
        # Apply smoothing to control
        alpha = 0.7  # Smoothing factor
        v = alpha * self.last_control_v + (1 - alpha) * v
        w = alpha * self.last_control_w + (1 - alpha) * w
        
        # Publish control
        self.publish_control(v, w)
        
        # Update last control values
        self.last_control_v = v
        self.last_control_w = w
        
        # Update control time
        self.last_control_time = time.time()
        self.control_count += 1
        
        # Log control timing periodically
        if self.control_count % 100 == 0:
            self.get_logger().debug(f"Control loop time: {(time.time() - start_time)*1000:.2f}ms")
    
    def publish_control(self, v, w):
        """Publish velocity command"""
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.cmd_vel_pub.publish(cmd)
    
    def publish_stop_command(self):
        """Publish stop command"""
        self.publish_control(0.0, 0.0)
    
    def publish_global_path(self):
        """Publish global path for visualization"""
        if self.global_path is None or len(self.global_path) < 2:
            return
        
        # Create path message
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = self.get_clock().now().to_msg()
        
        # Create poses for path
        for i in range(len(self.global_path)):
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = float(self.global_path[i, 0])
            pose.pose.position.y = float(self.global_path[i, 1])
            
            # Calculate orientation (if path has at least 2 points)
            if i < len(self.global_path) - 1:
                dx = self.global_path[i+1, 0] - self.global_path[i, 0]
                dy = self.global_path[i+1, 1] - self.global_path[i, 1]
                yaw = np.arctan2(dy, dx)
                
                # Convert to quaternion
                cy = np.cos(yaw * 0.5)
                sy = np.sin(yaw * 0.5)
                pose.pose.orientation.w = cy
                pose.pose.orientation.z = sy
            
            path_msg.poses.append(pose)
        
        # Publish path
        self.path_pub.publish(path_msg)
        self.path_published = True
    
    def publish_markers(self):
        """Publish visualization markers"""
        markers = MarkerArray()
        
        # Vehicle marker
        vehicle = Marker()
        vehicle.header.frame_id = 'map'
        vehicle.header.stamp = self.get_clock().now().to_msg()
        vehicle.ns = 'vehicle'
        vehicle.id = 0
        vehicle.type = Marker.ARROW
        vehicle.action = Marker.ADD
        vehicle.pose.position.x = self.current_pose[0]
        vehicle.pose.position.y = self.current_pose[1]
        
        # Convert yaw to quaternion
        cy = np.cos(self.current_pose[2] * 0.5)
        sy = np.sin(self.current_pose[2] * 0.5)
        vehicle.pose.orientation.w = cy
        vehicle.pose.orientation.z = sy
        
        vehicle.scale.x = 0.5  # Arrow length
        vehicle.scale.y = 0.2  # Arrow width
        vehicle.scale.z = 0.1  # Arrow height
        vehicle.color.r = 1.0
        vehicle.color.g = 0.0
        vehicle.color.b = 0.0
        vehicle.color.a = 1.0
        markers.markers.append(vehicle)
        
        # Goal marker
        if self.goal_position is not None:
            goal = Marker()
            goal.header.frame_id = 'map'
            goal.header.stamp = self.get_clock().now().to_msg()
            goal.ns = 'goal'
            goal.id = 1
            goal.type = Marker.SPHERE
            goal.action = Marker.ADD
            goal.pose.position.x = float(self.goal_position[0])
            goal.pose.position.y = float(self.goal_position[1])
            goal.pose.orientation.w = 1.0
            goal.scale.x = 0.3
            goal.scale.y = 0.3
            goal.scale.z = 0.3
            goal.color.r = 0.0
            goal.color.g = 1.0
            goal.color.b = 0.0
            goal.color.a = 1.0
            markers.markers.append(goal)
        
        # Publish markers
        self.marker_pub.publish(markers)
    
    def publish_stats(self):
        """Publish performance statistics"""
        if not USE_REALTIME_DWA:
            return
        
        # Get stats from DWA controller
        stats = self.dwa.get_performance_stats()
        
        # Create message
        msg = Float32MultiArray()
        
        # Pack stats into array
        msg.data = [
            float(stats.get("dwa_total_avg_ms", 0)),
            float(stats.get("last_total_time_ms", 0)),
            float(stats.get("last_trajectory_time_ms", 0)),
            float(stats.get("last_collision_time_ms", 0)),
            float(stats.get("last_control_time_ms", 0)),
            float(stats.get("collision_stats", {}).get("update_avg_ms", 0)),
            float(stats.get("collision_stats", {}).get("check_avg_ms", 0)),
            float(1.0 if stats.get("emergency", False) else 0.0)
        ]
        
        # Publish stats
        self.stats_pub.publish(msg)
        
        # Log stats
        if self.control_count % 10 == 0:  # Log every 10 seconds
            self.get_logger().info(
                f"DWA avg: {stats.get('dwa_total_avg_ms', 0):.2f}ms, "
                f"Collision avg: {stats.get('collision_stats', {}).get('check_avg_ms', 0):.2f}ms, "
                f"Emergency: {stats.get('emergency', False)}"
            )


def main(args=None):
    # Initialize ROS
    rclpy.init(args=args)
    
    try:
        # Create node
        node = F1TENTHRealtimeDWANode()
        
        # Use MultiThreadedExecutor for better performance
        from rclpy.executors import MultiThreadedExecutor
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        
        # Spin node
        while RUNNING and rclpy.ok():
            executor.spin_once(timeout_sec=0.01)
        
        # Clean up
        node.publish_stop_command()
        node.destroy_node()
    
    except Exception as e:
        print(f"Error in F1TENTH Real-time DWA node: {e}")
        traceback.print_exc()
    
    finally:
        # Shutdown ROS
        rclpy.shutdown()


if __name__ == '__main__':
    main() 