#!/usr/bin/env python3

import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point, Quaternion
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from builtin_interfaces.msg import Time

class DWAPlanner(Node):
    """
    Dynamic Window Approach (DWA) planner for F1TENTH using ROS2 Foxy.
    This class implements DWA algorithm for local planning and collision avoidance.
    Students should modify the plan() method to implement their own DWA algorithm.
    """
    
    def __init__(self):
        super().__init__('dwa_planner')
        
        # Load parameters
        self.declare_parameters(
            namespace='',
            parameters=[
                ('max_speed', 5.0),
                ('min_speed', 0.0),
                ('max_accel', 3.0),
                ('max_yawrate', 3.0),
                ('max_dyawrate', 10.0),
                ('v_resolution', 0.1),
                ('yawrate_resolution', 0.1),
                ('dt', 0.1),
                ('predict_time', 2.0),
                ('to_goal_cost_gain', 1.0),
                ('speed_cost_gain', 1.0),
                ('obstacle_cost_gain', 1.0),
                ('wheelbase', 0.33),
                ('vehicle_width', 0.3),
                ('vehicle_length', 0.5)
            ]
        )
        
        # Get parameters
        self.max_speed = self.get_parameter('max_speed').value           # maximum speed [m/s]
        self.min_speed = self.get_parameter('min_speed').value           # minimum speed [m/s]
        self.max_accel = self.get_parameter('max_accel').value           # maximum acceleration [m/s^2]
        self.max_yawrate = self.get_parameter('max_yawrate').value       # maximum yaw rate [rad/s]
        self.max_dyawrate = self.get_parameter('max_dyawrate').value     # maximum yaw acceleration [rad/s^2]
        self.v_resolution = self.get_parameter('v_resolution').value     # velocity resolution [m/s]
        self.yawrate_resolution = self.get_parameter('yawrate_resolution').value  # yawrate resolution [rad/s]
        self.dt = self.get_parameter('dt').value                         # time step [s]
        self.predict_time = self.get_parameter('predict_time').value     # prediction horizon [s]
        self.to_goal_cost_gain = self.get_parameter('to_goal_cost_gain').value  # cost gain for goal-directed behavior
        self.speed_cost_gain = self.get_parameter('speed_cost_gain').value      # cost gain for speed
        self.obstacle_cost_gain = self.get_parameter('obstacle_cost_gain').value  # cost gain for obstacle avoidance
        self.wheelbase = self.get_parameter('wheelbase').value          # vehicle wheelbase [m]
        self.vehicle_width = self.get_parameter('vehicle_width').value   # vehicle width [m]
        self.vehicle_length = self.get_parameter('vehicle_length').value # vehicle length [m]
        
        # Current state
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.curr_scan = None
        self.goal_x = 10.0  # default goal, will be updated based on waypoints
        self.goal_y = 0.0
        
        # Quality of Service settings
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            durability=QoSDurabilityPolicy.VOLATILE
        )
        
        # TF buffer
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Publishers and Subscribers
        self.drive_pub = self.create_publisher(
            AckermannDriveStamped, 
            '/drive', 
            qos_profile
        )
        
        self.traj_pub = self.create_publisher(
            MarkerArray, 
            '/dwa_trajectories', 
            qos_profile
        )
        
        self.selected_traj_pub = self.create_publisher(
            Marker, 
            '/selected_trajectory', 
            qos_profile
        )
        
        # Subscribe to odometry from particle filter
        self.odom_sub = self.create_subscription(
            Odometry,
            '/pf/pose/odom',  # Particle filter odometry topic
            self.odom_callback,
            qos_profile
        )
        
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile
        )
        
        self.waypoint_sub = self.create_subscription(
            Point,
            '/waypoint',
            self.waypoint_callback,
            qos_profile
        )
        
        # Timer for control loop
        self.timer = self.create_timer(self.dt, self.control_loop)
        
        self.get_logger().info("DWA Planner initialized")
    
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
    
    def scan_callback(self, msg):
        """Store the latest laser scan data"""
        self.curr_scan = msg
    
    def waypoint_callback(self, msg):
        """Update goal position from waypoint message"""
        self.goal_x = msg.x
        self.goal_y = msg.y
    
    def control_loop(self):
        """Main control loop that runs DWA planning"""
        if self.curr_scan is None:
            return  # Wait until we have scan data
        
        # Run DWA planning
        linear_velocity, steering_angle = self.plan()
        
        # Send command to the vehicle
        self.publish_drive_command(linear_velocity, steering_angle)
    
    def plan(self):
        """
        DWA Planning algorithm
        Returns:
            optimal_v: Linear velocity [m/s]
            optimal_steer: Steering angle [rad]
        
        # STUDENTS: IMPLEMENT YOUR DWA ALGORITHM HERE
        # This is where students will modify the code to implement their own DWA planner
        """
        # Current state
        x = np.array([self.x, self.y, self.yaw, self.v])
        
        # Calculate dynamic window based on current state
        v_min = max(self.min_speed, x[3] - self.max_accel * self.dt)
        v_max = min(self.max_speed, x[3] + self.max_accel * self.dt)
        
        # Simplified dynamic window for steering angle (converted from yaw rate)
        # This is a simplification - students should improve this
        dw = [v_min, v_max, -self.max_yawrate, self.max_yawrate]
        
        # Initialize best values
        best_cost = float('inf')
        best_v = 0.0
        best_steer = 0.0
        best_trajectory = None
        
        # Evaluate trajectories
        trajectories = []
        
        # Generate velocity and steering angle samples from dynamic window
        v_samples = np.arange(dw[0], dw[1], self.v_resolution)
        steer_samples = np.arange(dw[2], dw[3], self.yawrate_resolution)
        
        # If dynamic window is too small, use default values
        if len(v_samples) == 0:
            v_samples = np.array([max(0.1, self.v)])
        if len(steer_samples) == 0:
            steer_samples = np.array([0.0])
        
        for v in v_samples:
            for steer in steer_samples:
                # Predict trajectory with current v and steer
                trajectory = self.predict_trajectory(x, v, steer)
                
                # Calculate cost
                to_goal_cost = self.calc_to_goal_cost(trajectory, self.goal_x, self.goal_y)
                speed_cost = self.calc_speed_cost(trajectory, self.max_speed)
                obstacle_cost = self.calc_obstacle_cost(trajectory, self.curr_scan)
                
                # Total cost
                cost = (
                    self.to_goal_cost_gain * to_goal_cost + 
                    self.speed_cost_gain * speed_cost + 
                    self.obstacle_cost_gain * obstacle_cost
                )
                
                trajectories.append((trajectory, cost, v, steer))
                
                # Update best trajectory
                if cost < best_cost:
                    best_cost = cost
                    best_v = v
                    best_steer = steer
                    best_trajectory = trajectory
        
        # Visualize trajectories
        self.visualize_trajectories(trajectories)
        
        # Publish best trajectory
        if best_trajectory is not None:
            self.publish_selected_trajectory(best_trajectory)
        
        return best_v, best_steer
    
    def predict_trajectory(self, x_init, v, steer):
        """
        Predict trajectory with given velocity and steering angle
        
        Args:
            x_init: Initial state [x, y, yaw, v]
            v: Linear velocity [m/s]
            steer: Steering angle [rad]
        
        Returns:
            trajectory: Predicted trajectory as array of states
        """
        trajectory = []
        x = x_init.copy()
        time = 0.0
        
        # Define number of prediction steps based on predict_time and dt
        steps = int(self.predict_time / self.dt)
        
        for i in range(steps):
            # Use bicycle model for prediction
            x = self.motion_model(x, v, steer, self.dt)
            trajectory.append(x.copy())
            time += self.dt
        
        return np.array(trajectory)
    
    def motion_model(self, x, v, steer, dt):
        """
        Motion model: Bicycle model
        
        Args:
            x: State [x, y, yaw, v]
            v: Linear velocity [m/s]
            steer: Steering angle [rad]
            dt: Time step [s]
        
        Returns:
            next_state: Next state after applying control inputs
        """
        # Bicycle model
        next_state = np.array([0.0, 0.0, 0.0, 0.0])
        
        # Calculate yaw rate from steering angle (simple conversion)
        # tan(steer) = L * yaw_rate / v
        if abs(v) > 0.001:  # Avoid division by zero
            yaw_rate = math.tan(steer) * v / self.wheelbase
        else:
            yaw_rate = 0.0
        
        next_state[0] = x[0] + v * math.cos(x[2]) * dt
        next_state[1] = x[1] + v * math.sin(x[2]) * dt
        next_state[2] = x[2] + yaw_rate * dt
        next_state[3] = v
        
        return next_state
    
    def calc_to_goal_cost(self, trajectory, goal_x, goal_y):
        """
        Calculate cost to reach goal
        Smaller values are better
        """
        # Distance to goal from predicted final position
        dx = trajectory[-1, 0] - goal_x
        dy = trajectory[-1, 1] - goal_y
        dist_to_goal = math.sqrt(dx**2 + dy**2)
        
        # Heading error
        goal_angle = math.atan2(goal_y - trajectory[0, 1], goal_x - trajectory[0, 0])
        heading_error = abs(self.angle_diff(trajectory[-1, 2], goal_angle))
        
        # Weighted sum
        cost = dist_to_goal + heading_error
        
        return cost
    
    def calc_speed_cost(self, trajectory, target_speed):
        """
        Calculate speed cost
        Penalize deviation from target speed
        """
        # Speed cost (prefer to drive at target_speed)
        speed_cost = abs(target_speed - trajectory[-1, 3])
        
        return speed_cost
    
    def calc_obstacle_cost(self, trajectory, scan):
        """
        Calculate obstacle cost from laser scan data
        """
        if scan is None:
            return float('inf')
        
        # Minimum distance to obstacles along trajectory
        min_dist = float('inf')
        
        # Extract ranges from laser scan
        ranges = np.array(scan.ranges)
        angles = np.linspace(scan.angle_min, scan.angle_max, len(scan.ranges))
        
        for state in trajectory:
            # Transform from global coordinates to robot coordinates
            x_global = state[0]
            y_global = state[1]
            yaw_global = state[2]
            
            # Calculate robot-relative coordinates of each scan point
            for i in range(len(ranges)):
                if math.isinf(ranges[i]) or ranges[i] > scan.range_max:
                    continue
                
                # Calculate obstacle position in global frame
                angle = angles[i]
                obstacle_x_robot = ranges[i] * math.cos(angle)
                obstacle_y_robot = ranges[i] * math.sin(angle)
                
                # Transform to global frame (simplified for demonstration)
                obstacle_x_global = self.x + obstacle_x_robot * math.cos(self.yaw) - obstacle_y_robot * math.sin(self.yaw)
                obstacle_y_global = self.y + obstacle_x_robot * math.sin(self.yaw) + obstacle_y_robot * math.cos(self.yaw)
                
                # Distance from trajectory point to obstacle in global frame
                dist = math.sqrt((x_global - obstacle_x_global)**2 + (y_global - obstacle_y_global)**2)
                
                if dist < min_dist:
                    min_dist = dist
        
        # Calculate cost (higher for closer obstacles)
        if min_dist < 0.5:  # If very close to obstacle
            return float('inf')  # Collision imminent
        elif min_dist < 1.0:
            return 1.0 / min_dist  # Increase cost as distance decreases
        else:
            return 0.0  # No significant obstacle cost
    
    def visualize_trajectories(self, trajectories):
        """Visualize all evaluated trajectories and the best one for RVIZ2"""
        marker_array = MarkerArray()
        
        # Visualize all trajectories
        for i, (traj, cost, _, _) in enumerate(trajectories):
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "trajectories"
            marker.id = i
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.02  # Line width
            
            # Color based on cost (green = low cost, red = high cost)
            marker.color.a = 0.5
            cost_norm = min(1.0, cost / 100.0)  # Normalize cost
            marker.color.r = cost_norm
            marker.color.g = 1.0 - cost_norm
            marker.color.b = 0.0
            
            # Add trajectory points
            for point in traj:
                p = Point()
                p.x = point[0]
                p.y = point[1]
                p.z = 0.0
                marker.points.append(p)
            
            marker_array.markers.append(marker)
        
        # Publish all trajectories
        self.traj_pub.publish(marker_array)
    
    def publish_selected_trajectory(self, trajectory):
        """Publish the selected best trajectory for RVIZ2"""
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "selected_trajectory"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.05  # Line width
        
        # Best trajectory in blue
        marker.color.a = 1.0
        marker.color.r = 0.0
        marker.color.g = 0.0
        marker.color.b = 1.0
        
        # Add trajectory points
        for point in trajectory:
            p = Point()
            p.x = point[0]
            p.y = point[1]
            p.z = 0.0
            marker.points.append(p)
        
        self.selected_traj_pub.publish(marker)
    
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
    
    def angle_diff(self, angle1, angle2):
        """Calculate the smallest difference between two angles"""
        return math.atan2(math.sin(angle1 - angle2), math.cos(angle1 - angle2))


def main(args=None):
    rclpy.init(args=args)
    
    dwa_planner = DWAPlanner()
    
    rclpy.spin(dwa_planner)
    
    # Destroy the node explicitly
    dwa_planner.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()