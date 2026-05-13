#!/usr/bin/env python3

import os
import time
import math
import numpy as np
from numpy import array as npa

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.parameter import Parameter
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.exceptions import ParameterAlreadyDeclaredException

from std_msgs.msg import Header
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Twist, Vector3
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
import tf_transformations

# Import Stanley controller
from dwa_planner_stanley.stanley_controller import StanleyController

# Pure Python DWA implementation - used only as fallback
from dwa_planner_stanley.dwa_python import DWACore
USING_CYTHON = False

# Flag to use C++ DWA node instead of internal Python implementation
USE_CPP_DWA = True

class DWAStanleyNode(Node):
    """
    ROS2 Node for DWA path planning with Stanley control
    """
    def __init__(self):
        super().__init__('dwa_stanley_node')
        
        # Declare parameters
        self.declare_basic_parameters()
        
        # Get parameters
        self.use_sim_time = self.get_parameter('use_sim_time').value
        self.path_file = self.get_parameter('path_file').value
        self.update_rate = self.get_parameter('update_rate').value
        self.global_frame = self.get_parameter('global_frame').value
        self.vehicle_frame = self.get_parameter('vehicle_frame').value
        self.publish_tf = self.get_parameter('publish_tf').value
        self.use_cpp_dwa = self.get_parameter('use_cpp_dwa').value
        
        # Topic names
        self.odom_topic = self.get_parameter('topics.odom').value
        self.cmd_vel_topic = self.get_parameter('topics.cmd_vel').value
        self.global_path_topic = self.get_parameter('topics.global_path').value
        self.trajectory_topic = self.get_parameter('topics.trajectory').value
        self.candidate_trajectories_topic = self.get_parameter('topics.candidate_trajectories').value
        
        # Load DWA parameters from yaml config
        self.declare_dwa_parameters()
        self.load_dwa_parameters()
        
        # Load Stanley parameters from yaml config
        self.declare_stanley_parameters()
        self.load_stanley_parameters()
        
        # Initialize controllers
        self.init_controllers()
        
        # Initialize vehicle state
        self.vehicle_x = 0.0
        self.vehicle_y = 0.0
        self.vehicle_yaw = 0.0
        self.vehicle_v = 0.0
        self.vehicle_steering = 0.0
        
        # Initialize trajectory data
        self.current_trajectory = None
        self.candidate_trajectories = []
        self.target_point_idx = 0
        self.goal_point = None
        
        # Current best trajectory from C++ node
        self.cpp_trajectory = None
        
        # Obstacle data
        self.obstacles = np.array([])  # Empty by default
        
        # Publishers and subscribers
        self.create_publishers()
        self.create_subscribers()
        
        # Create transform broadcaster if needed
        if self.publish_tf:
            self.tf_broadcaster = TransformBroadcaster(self)
        
        # Load global path (must be after publishers are created)
        self.load_global_path()
        
        # Create timer for control loop
        self.control_timer = self.create_timer(1.0 / self.update_rate, self.control_callback)
        
        # Log initialization message
        if self.use_cpp_dwa:
            self.get_logger().info("DWA Stanley Node initialized (Using C++ DWA Core)")
        else:
            self.get_logger().info("DWA Stanley Node initialized (Using Pure Python DWA)")
        
        # 오도메트리 처리 스로틀링을 위한 변수
        self.last_odom_process_time = self.get_clock().now()
        self.odom_throttle_rate = 0.1  # 10Hz로 제한
        
        # 속도 계산을 위한 변수들
        self.prev_x = None
        self.prev_y = None 
        self.prev_yaw = None
        self.prev_time = None
        self.vehicle_v = 0.0  # 초기 속도
    
    def declare_basic_parameters(self):
        """Declare basic parameters with exception handling"""
        param_list = [
            ('use_sim_time', True),
            ('path_file', 'default.npy'),
            ('update_rate', 20.0),
            ('global_frame', 'map'),
            ('vehicle_frame', 'base_link'),
            ('publish_tf', True),
            ('topics.odom', '/odom'),
            ('topics.cmd_vel', '/cmd_vel'),
            ('topics.global_path', '/global_path'),
            ('topics.trajectory', '/trajectory'),
            ('topics.candidate_trajectories', '/candidate_trajectories'),
            ('use_cpp_dwa', USE_CPP_DWA)
        ]
        
        for name, default_value in param_list:
            try:
                self.declare_parameter(name, default_value)
            except ParameterAlreadyDeclaredException:
                # Parameter already declared, just continue
                pass
    
    def declare_dwa_parameters(self):
        """Declare DWA parameters from YAML config"""
        # Basic parameters
        dwa_params = [
            ('dwa_planner.look_ahead_point', 50),
            ('dwa_planner.max_speed_ms', 8.0),
            ('dwa_planner.min_speed_ms', 0.5),
            ('dwa_planner.max_accel_ms', 3.0),
            ('dwa_planner.max_steering_rad', 0.5),
            ('dwa_planner.min_steering_rad', -0.5),
            ('dwa_planner.max_steering_rate_rad', 1.0),
            ('dwa_planner.wheelbase', 0.33),
            
            # DWA algorithm parameters
            ('dwa_planner.num_speed_sample', 7),
            ('dwa_planner.num_steering_sample', 11),
            ('dwa_planner.predict_time', 2.0),
            ('dwa_planner.dt', 0.1),
            ('dwa_planner.steer_window_rad', 0.2),
            ('dwa_planner.velocity_window_ms', 2.0),
            
            # Cost function weights
            ('dwa_planner.weight_to_goal', 0.5),
            ('dwa_planner.weight_speed', 0.1),
            ('dwa_planner.weight_obstacle', 2.0),
            
            # Grid parameters for obstacle cost
            ('dwa_planner.grid_size', 0.2),
            ('dwa_planner.grid_forward_range', 5.0),
            ('dwa_planner.grid_backward_range', 1.0),
            ('dwa_planner.grid_side_range', 3.0),
            
            # Vehicle parameters
            ('dwa_planner.vehicle_width', 0.2),
            ('dwa_planner.vehicle_length', 0.4),
            
            # Safety parameters
            ('dwa_planner.obstacle_safety_distance', 0.5)
        ]
        
        for name, default_value in dwa_params:
            try:
                self.declare_parameter(name, default_value)
            except ParameterAlreadyDeclaredException:
                # Parameter already declared, just continue
                pass
    
    def declare_stanley_parameters(self):
        """Declare Stanley parameters from YAML config"""
        # Basic parameters
        stanley_params = [
            ('stanley_controller.wheelbase', 0.33),
            ('stanley_controller.k_gain', 2.5),
            ('stanley_controller.k_soft', 1.0),
            ('stanley_controller.max_steering_angle', 0.5),
            
            # Lookahead parameters
            ('stanley_controller.lookahead_distance', 1.0),
            ('stanley_controller.lookahead_points', 5),
            
            # Speed control parameters
            ('stanley_controller.target_speed', 2.0),
            ('stanley_controller.max_speed', 8.0),
            ('stanley_controller.min_speed', 0.5),
            ('stanley_controller.speed_lookahead', 10),
            
            # Path tracking parameters
            ('stanley_controller.path_interp_distance', 0.1),
            
            # Safety parameters
            ('stanley_controller.max_steering_change_rate', 0.3)
        ]
        
        for name, default_value in stanley_params:
            try:
                self.declare_parameter(name, default_value)
            except ParameterAlreadyDeclaredException:
                # Parameter already declared, just continue
                pass
    
    def load_dwa_parameters(self):
        """Load DWA parameters from ROS parameters"""
        # Basic parameters
        self.dwa_params = {
            'look_ahead_point': self.get_parameter('dwa_planner.look_ahead_point').value,
            'max_speed_ms': self.get_parameter('dwa_planner.max_speed_ms').value,
            'min_speed_ms': self.get_parameter('dwa_planner.min_speed_ms').value,
            'max_accel_ms': self.get_parameter('dwa_planner.max_accel_ms').value,
            'max_steering_rad': self.get_parameter('dwa_planner.max_steering_rad').value,
            'min_steering_rad': self.get_parameter('dwa_planner.min_steering_rad').value,
            'max_steering_rate_rad': self.get_parameter('dwa_planner.max_steering_rate_rad').value,
            'wheelbase': self.get_parameter('dwa_planner.wheelbase').value,
            
            # DWA algorithm parameters
            'num_speed_sample': self.get_parameter('dwa_planner.num_speed_sample').value,
            'num_steering_sample': self.get_parameter('dwa_planner.num_steering_sample').value,
            'predict_time': self.get_parameter('dwa_planner.predict_time').value,
            'dt': self.get_parameter('dwa_planner.dt').value,
            'steer_window_rad': self.get_parameter('dwa_planner.steer_window_rad').value,
            'velocity_window_ms': self.get_parameter('dwa_planner.velocity_window_ms').value,
            
            # Cost function weights
            'weight_to_goal': self.get_parameter('dwa_planner.weight_to_goal').value,
            'weight_speed': self.get_parameter('dwa_planner.weight_speed').value,
            'weight_obstacle': self.get_parameter('dwa_planner.weight_obstacle').value,
            
            # Grid parameters for obstacle cost
            'grid_size': self.get_parameter('dwa_planner.grid_size').value,
            'grid_forward_range': self.get_parameter('dwa_planner.grid_forward_range').value,
            'grid_backward_range': self.get_parameter('dwa_planner.grid_backward_range').value,
            'grid_side_range': self.get_parameter('dwa_planner.grid_side_range').value,
            
            # Vehicle parameters
            'vehicle_width': self.get_parameter('dwa_planner.vehicle_width').value,
            'vehicle_length': self.get_parameter('dwa_planner.vehicle_length').value,
            
            # Safety parameters
            'obstacle_safety_distance': self.get_parameter('dwa_planner.obstacle_safety_distance').value,
        }
    
    def load_stanley_parameters(self):
        """Load Stanley parameters from ROS parameters"""
        # Basic parameters
        self.stanley_params = {
            'wheelbase': self.get_parameter('stanley_controller.wheelbase').value,
            'k_gain': self.get_parameter('stanley_controller.k_gain').value,
            'k_soft': self.get_parameter('stanley_controller.k_soft').value,
            'max_steering_angle': self.get_parameter('stanley_controller.max_steering_angle').value,
            
            # Lookahead parameters
            'lookahead_distance': self.get_parameter('stanley_controller.lookahead_distance').value,
            'lookahead_points': self.get_parameter('stanley_controller.lookahead_points').value,
            
            # Speed control parameters
            'target_speed': self.get_parameter('stanley_controller.target_speed').value,
            'max_speed': self.get_parameter('stanley_controller.max_speed').value,
            'min_speed': self.get_parameter('stanley_controller.min_speed').value,
            'speed_lookahead': self.get_parameter('stanley_controller.speed_lookahead').value,
            
            # Path tracking parameters
            'path_interp_distance': self.get_parameter('stanley_controller.path_interp_distance').value,
            
            # Safety parameters
            'max_steering_change_rate': self.get_parameter('stanley_controller.max_steering_change_rate').value,
        }
    
    def init_controllers(self):
        """Initialize DWA and Stanley controllers"""
        # Initialize DWA controller
        self.dwa = DWACore(
            wheelbase=self.dwa_params['wheelbase'],
            max_speed_ms=self.dwa_params['max_speed_ms'],
            min_speed_ms=self.dwa_params['min_speed_ms'],
            max_accel_ms=self.dwa_params['max_accel_ms'],
            max_steering_rad=self.dwa_params['max_steering_rad'],
            min_steering_rad=self.dwa_params['min_steering_rad'],
            max_steering_rate_rad=self.dwa_params['max_steering_rate_rad'],
            num_speed_sample=self.dwa_params['num_speed_sample'],
            num_steering_sample=self.dwa_params['num_steering_sample'],
            predict_time=self.dwa_params['predict_time'],
            dt=self.dwa_params['dt'],
            weight_to_goal=self.dwa_params['weight_to_goal'],
            weight_speed=self.dwa_params['weight_speed'],
            weight_obstacle=self.dwa_params['weight_obstacle'],
            steer_window_rad=self.dwa_params['steer_window_rad'],
            velocity_window_ms=self.dwa_params['velocity_window_ms'],
            grid_size=self.dwa_params['grid_size'],
            grid_forward_range=self.dwa_params['grid_forward_range'],
            grid_backward_range=self.dwa_params['grid_backward_range'],
            grid_side_range=self.dwa_params['grid_side_range'],
            vehicle_width=self.dwa_params['vehicle_width'],
            vehicle_length=self.dwa_params['vehicle_length'],
            obstacle_safety_distance=self.dwa_params['obstacle_safety_distance']
        )
        
        # Initialize Stanley controller
        self.stanley = StanleyController(
            wheelbase=self.stanley_params['wheelbase'],
            k_gain=self.stanley_params['k_gain'],
            k_soft=self.stanley_params['k_soft'],
            max_steering_angle=self.stanley_params['max_steering_angle'],
            lookahead_distance=self.stanley_params['lookahead_distance'],
            lookahead_points=self.stanley_params['lookahead_points'],
            target_speed=self.stanley_params['target_speed'],
            max_speed=self.stanley_params['max_speed'],
            min_speed=self.stanley_params['min_speed'],
            speed_lookahead=self.stanley_params['speed_lookahead'],
            path_interp_distance=self.stanley_params['path_interp_distance'],
            max_steering_change_rate=self.stanley_params['max_steering_change_rate']
        )
    
    def load_global_path(self):
        """Load global path from file"""
        # Try to find the file in the paths directory
        paths_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'paths')
        path_file = os.path.join(paths_dir, self.path_file)
        
        try:
            if os.path.exists(path_file):
                self.global_path = np.load(path_file)
                self.get_logger().info(f"Loaded global path from {path_file} with {len(self.global_path)} points")
                
                # Set path in Stanley controller
                self.stanley.set_path(self.global_path)
                
                # Publish global path
                self.publish_global_path()
            else:
                self.get_logger().error(f"Path file {path_file} not found")
                self.global_path = None
        except Exception as e:
            self.get_logger().error(f"Failed to load path file: {e}")
            self.global_path = None
    
    def create_publishers(self):
        """Create ROS publishers"""
        # Command publisher
        self.cmd_vel_pub = self.create_publisher(
            Twist,
            self.cmd_vel_topic,
            10
        )
        
        # Global path publisher
        self.global_path_pub = self.create_publisher(
            Path,
            self.global_path_topic,
            10
        )
        
        # Trajectory publisher
        self.trajectory_pub = self.create_publisher(
            Path,
            self.trajectory_topic,
            10
        )
        
        # Candidate trajectories publisher
        self.candidates_pub = self.create_publisher(
            MarkerArray,
            self.candidate_trajectories_topic,
            10
        )
        
        # Goal point publisher
        self.goal_point_pub = self.create_publisher(
            Marker,
            '/goal_point',
            10
        )
        
        # Trajectory request publisher (for C++ DWA node)
        if self.use_cpp_dwa:
            self.trajectory_request_pub = self.create_publisher(
                PoseStamped,
                '/trajectory_request',
                10
            )
    
    def create_subscribers(self):
        """Create all subscribers"""
        # Odometry subscriber (이제 PoseStamped 메시지를 받음)
        self.odom_sub = self.create_subscription(
            PoseStamped,
            self.odom_topic,
            self.odom_callback,
            10
        )
        
        # If using C++ DWA, subscribe to trajectory topic
        if self.use_cpp_dwa:
            self.trajectory_sub = self.create_subscription(
                Path,
                '/dwa_trajectory',
                self.trajectory_callback,
                10
            )
    
    def odom_callback(self, msg):
        """Callback for pose data"""
        try:
            # 스로틀링 - 마지막 처리 이후 0.1초 이내면 무시
            current_time = self.get_clock().now()
            dt = (current_time - self.last_odom_process_time).nanoseconds / 1e9
            if dt < self.odom_throttle_rate:
                return  # 너무 빈번한 메시지는 무시
            
            self.last_odom_process_time = current_time
            self.get_logger().info('Received pose message')
            
            # Process pose message
            x = msg.pose.position.x
            y = msg.pose.position.y
            
            # Extract orientation (quaternion to euler)
            q = msg.pose.orientation
            quaternion = [q.x, q.y, q.z, q.w]
            _, _, yaw = tf_transformations.euler_from_quaternion(quaternion)
            
            # 속도 계산 (이전 위치와 현재 위치를 비교)
            current_time_sec = current_time.nanoseconds / 1e9
            if self.prev_x is not None and self.prev_time is not None:
                # 시간 간격 계산
                time_diff = current_time_sec - self.prev_time
                if time_diff > 0:
                    # 거리 계산
                    dist = math.sqrt((x - self.prev_x)**2 + (y - self.prev_y)**2)
                    # 속도 계산 (m/s)
                    self.vehicle_v = dist / time_diff
                    
                    # 너무 큰 속도값은 이상치로 간주하고 제한
                    max_reasonable_speed = 10.0  # m/s
                    if self.vehicle_v > max_reasonable_speed:
                        self.vehicle_v = max_reasonable_speed
            
            # 현재 상태 저장
            self.prev_x = x
            self.prev_y = y
            self.prev_yaw = yaw
            self.prev_time = current_time_sec
            
            # Update vehicle state
            self.vehicle_x = x
            self.vehicle_y = y
            self.vehicle_yaw = yaw
            
            # Publish transform if enabled
            if self.publish_tf:
                position = (x, y, 0.0)
                orientation = (q.x, q.y, q.z, q.w)
                self.publish_transform(position, orientation)
            
            # Add debug logging
            self.get_logger().info(f'Processed pose: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}, v={self.vehicle_v:.2f}')
        except Exception as e:
            self.get_logger().error(f'Error in odom_callback: {str(e)}')
    
    def publish_transform(self, position, orientation):
        """
        Publish transform from global frame to vehicle frame
        
        Args:
            position: Position from odometry
            orientation: Orientation from odometry
        """
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.global_frame
        t.child_frame_id = self.vehicle_frame
        
        # Set translation
        t.transform.translation.x = position[0]
        t.transform.translation.y = position[1]
        t.transform.translation.z = position[2]
        
        # Set rotation
        t.transform.rotation.x = orientation[0]
        t.transform.rotation.y = orientation[1]
        t.transform.rotation.z = orientation[2]
        t.transform.rotation.w = orientation[3]
        
        # Send the transform
        self.tf_broadcaster.sendTransform(t)
    
    def publish_global_path(self):
        """Publish the global path as a Path message"""
        if self.global_path is None:
            return
            
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.global_frame
        
        # Create poses from path points
        for i in range(len(self.global_path)):
            pose = PoseStamped()
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.header.frame_id = self.global_frame
            
            pose.pose.position.x = self.global_path[i, 0]
            pose.pose.position.y = self.global_path[i, 1]
            pose.pose.position.z = 0.0
            
            # Convert yaw to quaternion if available
            if self.global_path.shape[1] > 2:
                yaw = self.global_path[i, 2]
                q = tf_transformations.quaternion_from_euler(0, 0, yaw)
                pose.pose.orientation.x = q[0]
                pose.pose.orientation.y = q[1]
                pose.pose.orientation.z = q[2]
                pose.pose.orientation.w = q[3]
            else:
                pose.pose.orientation.w = 1.0
            
            msg.poses.append(pose)
        
        self.global_path_pub.publish(msg)
    
    def publish_trajectory(self, trajectory):
        """
        Publish the current trajectory as a Path message
        
        Args:
            trajectory (np.ndarray): Trajectory as numpy array with shape (N, 5) [x, y, yaw, v, steering]
        """
        if trajectory is None or len(trajectory) == 0:
            return
            
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.global_frame
        
        # Create poses from trajectory points
        for i in range(len(trajectory)):
            pose = PoseStamped()
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.header.frame_id = self.global_frame
            
            pose.pose.position.x = trajectory[i, 0]
            pose.pose.position.y = trajectory[i, 1]
            pose.pose.position.z = 0.0
            
            # Convert yaw to quaternion
            yaw = trajectory[i, 2]
            q = tf_transformations.quaternion_from_euler(0, 0, yaw)
            pose.pose.orientation.x = q[0]
            pose.pose.orientation.y = q[1]
            pose.pose.orientation.z = q[2]
            pose.pose.orientation.w = q[3]
            
            msg.poses.append(pose)
        
        self.trajectory_pub.publish(msg)
    
    def publish_candidate_trajectories(self, trajectories):
        """
        Publish candidate trajectories as a MarkerArray
        
        Args:
            trajectories (list): List of numpy arrays with shape (N, 5) [x, y, yaw, v, steering]
        """
        if trajectories is None or len(trajectories) == 0:
            return
            
        marker_array = MarkerArray()
        
        # Create markers for each trajectory
        for i, traj in enumerate(trajectories):
            if traj is None or len(traj) == 0:
                continue
                
            marker = Marker()
            marker.header.frame_id = self.global_frame
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "candidate_trajectories"
            marker.id = i
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            
            # Set line properties
            marker.scale.x = 0.02  # line width
            marker.color.a = 0.3  # alpha
            marker.color.r = 0.8
            marker.color.g = 0.2
            marker.color.b = 0.2
            
            # Add trajectory points
            for j in range(len(traj)):
                p = Point()
                p.x = traj[j, 0]
                p.y = traj[j, 1]
                p.z = 0.05  # small z-offset for visualization
                marker.points.append(p)
            
            marker_array.markers.append(marker)
        
        self.candidates_pub.publish(marker_array)
    
    def trajectory_callback(self, msg):
        """Callback for trajectory message from C++ DWA node"""
        try:
            self.get_logger().info(f'Received trajectory with {len(msg.poses)} points')
            
            if len(msg.poses) == 0:
                self.get_logger().warn('Received empty trajectory')
                return
                
            # Path 메시지에서 정보 추출
            # 첫 번째 포즈는 제어 명령 정보를 담고 있음
            first_pose = msg.poses[0].pose
            
            # 속도와 스티어링 정보 추출 (C++ 노드에서 인코딩된 방식에 따라 조정 필요)
            # 여기서는 position.z를 속도로, orientation.w를 스티어링 각도로 가정
            velocity = first_pose.position.z  # C++ 노드가 속도를 position.z에 저장한다고 가정
            steering = first_pose.orientation.w  # C++ 노드가 스티어링을 orientation.w에 저장한다고 가정
            
            # 간단한 자체 데이터 구조로 저장
            class SimpleTrajectory:
                def __init__(self, v, steering):
                    self.velocity = v
                    self.steering = steering
                    
            self.cpp_trajectory = SimpleTrajectory(velocity, steering)
            
            # 로그
            self.get_logger().info(f'Extracted control: v={velocity:.2f}, steering={steering:.2f}')
            
        except Exception as e:
            self.get_logger().error(f'Error in trajectory_callback: {str(e)}')
    
    def publish_goal_point(self):
        """Publish current goal point for visualization"""
        if self.goal_point is None:
            return
            
        marker = Marker()
        marker.header.frame_id = self.global_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "goal_point"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        
        # Set position
        marker.pose.position.x = self.goal_point[0]
        marker.pose.position.y = self.goal_point[1]
        marker.pose.position.z = 0.0
        
        # Set orientation (identity)
        marker.pose.orientation.w = 1.0
        
        # Set scale
        marker.scale.x = 0.5
        marker.scale.y = 0.5
        marker.scale.z = 0.5
        
        # Set color (yellow)
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        
        # Publish marker
        self.goal_point_pub.publish(marker)
    
    def select_goal_point(self):
        """
        Select goal point along the global path
        Returns numpy array [x, y] of goal point
        """
        if len(self.global_path) < 2:
            self.get_logger().warn('Global path too short to select goal point')
            return None
            
        # Find closest point on path to current position
        min_dist = float('inf')
        closest_idx = 0
        
        for i in range(len(self.global_path)):
            px = self.global_path[i][0]
            py = self.global_path[i][1]
            
            # Calculate distance to this point
            dist = math.sqrt((self.vehicle_x - px)**2 + (self.vehicle_y - py)**2)
            
            if dist < min_dist:
                min_dist = dist
                closest_idx = i
                
        # Look ahead a certain number of points
        look_ahead = self.dwa_params.get('look_ahead_point', 50)
        target_idx = min(closest_idx + look_ahead, len(self.global_path) - 1)
        
        # Store target index for logging
        self.target_point_idx = target_idx
        
        # Return goal point coordinates
        return np.array([
            self.global_path[target_idx][0],
            self.global_path[target_idx][1]
        ])
    
    def apply_stanley_control(self, v_command, steering_command):
        """
        Apply Stanley control to refine the DWA output
        Returns (speed, steering) tuple
        """
        # Initialize Stanley controller if not already done
        if not hasattr(self, 'stanley') or self.stanley is None:
            from dwa_planner_stanley.stanley_controller import StanleyController
            self.stanley = StanleyController(self.stanley_params)
            self.stanley.set_path(self.global_path)
        
        # Update Stanley controller state
        self.stanley.update_state(
            self.vehicle_x,
            self.vehicle_y,
            self.vehicle_yaw,
            self.vehicle_v,
            steering_command
        )
        
        # Run Stanley control
        stanley_steering, stanley_speed = self.stanley.control()
        
        # Use Stanley steering and DWA velocity
        return v_command, stanley_steering
    
    def request_dwa_trajectory(self):
        """Request trajectory from C++ DWA node"""
        if self.goal_point is None:
            return
            
        # 커스텀 메시지 대신 PoseStamped 사용 
        from geometry_msgs.msg import PoseStamped
        
        request = PoseStamped()
        request.header.stamp = self.get_clock().now().to_msg()
        request.header.frame_id = self.global_frame
        
        # 현재 위치 및 목표 설정
        request.pose.position.x = self.goal_point[0]
        request.pose.position.y = self.goal_point[1]
        request.pose.position.z = 0.0
        
        # 현재 위치와 속도 정보는 쿼터니언과 방향 필드에 인코딩
        from tf_transformations import quaternion_from_euler
        q = quaternion_from_euler(0, 0, self.vehicle_yaw)
        request.pose.orientation.x = q[0]
        request.pose.orientation.y = q[1]
        request.pose.orientation.z = q[2]
        request.pose.orientation.w = q[3]
        
        # 발행
        self.trajectory_request_pub.publish(request)
        self.get_logger().info(f'Requested trajectory to goal: x={self.goal_point[0]:.2f}, y={self.goal_point[1]:.2f}')
    
    def control_callback(self):
        """Main control loop"""
        try:
            self.get_logger().info("Control callback started")
            
            # Skip if we don't have a valid global path
            if len(self.global_path) < 2:
                self.get_logger().warn('No valid global path available. Skipping control.')
                return
                
            # Skip if vehicle odometry is not received yet
            if self.vehicle_x is None or self.vehicle_y is None:
                self.get_logger().info('Waiting for odometry data...')
                return
                
            # Get current goal point along the global path
            self.goal_point = self.select_goal_point()
            
            # Log goal point
            if self.goal_point is not None:
                self.get_logger().info(f'Selected goal: x={self.goal_point[0]:.2f}, y={self.goal_point[1]:.2f}, idx={self.target_point_idx}')
                
            # Publish goal point for visualization
            self.publish_goal_point()
            
            if self.use_cpp_dwa:
                # Request trajectory from C++ DWA node
                self.request_dwa_trajectory()
                
                # Use the trajectory received via callback
                if self.cpp_trajectory is not None:
                    # Find the best trajectory's first point
                    v = self.cpp_trajectory.velocity
                    steering = self.cpp_trajectory.steering
                    
                    # Use Stanley controller to refine the control
                    speed, steering = self.apply_stanley_control(v, steering)
                    
                    # Publish the control command
                    self.publish_cmd_vel(speed, steering)
                    
                    # Log control commands
                    self.get_logger().info(f'Control: speed={speed:.2f}, steering={steering:.2f}')
                else:
                    self.get_logger().warn('No valid trajectory received from C++ DWA node')
            else:
                # Using Python DWA implementation
                x = self.vehicle_x
                y = self.vehicle_y
                yaw = self.vehicle_yaw
                v = self.vehicle_v
                steering = self.vehicle_steering
                
                self.get_logger().info(f'Running Python DWA planning with state: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}, v={v:.2f}')
                
                # Run DWA algorithm
                try:
                    start_time = time.time()
                    u, predicted_trajectory, all_trajectories = self.dwa_planner.planning(
                        x, y, yaw, v, steering, self.goal_point, self.obstacles
                    )
                    end_time = time.time()
                    
                    # Get the best control command
                    v_command = u[0]
                    steering_command = u[1]
                    
                    # Use Stanley controller to refine the control
                    speed, steering = self.apply_stanley_control(v_command, steering_command)
                    
                    # Store current trajectory for visualization
                    self.current_trajectory = predicted_trajectory
                    self.candidate_trajectories = all_trajectories
                    
                    # Publish the best trajectory and candidates
                    self.publish_trajectory(predicted_trajectory)
                    self.publish_candidate_trajectories(all_trajectories)
                    
                    # Publish the control command
                    self.publish_cmd_vel(speed, steering)
                    
                    # Log planning information
                    self.get_logger().info(
                        f'DWA planning took {(end_time-start_time)*1000:.1f}ms, '
                        f'Control: speed={speed:.2f}, steering={steering:.2f}'
                    )
                except Exception as e:
                    self.get_logger().error(f'Error in DWA planning: {str(e)}')
        except Exception as e:
            self.get_logger().error(f'Error in control_callback: {str(e)}')
    
    def publish_cmd_vel(self, speed, steering):
        """
        Publish command velocity
        
        Args:
            speed (float): Target linear velocity [m/s]
            steering (float): Steering angle [rad]
        """
        msg = Twist()
        
        # Linear velocity (forward)
        msg.linear.x = speed
        msg.linear.y = 0.0
        msg.linear.z = 0.0
        
        # Angular velocity (derived from steering)
        # For Ackermann steering: w = v * tan(steering) / wheelbase
        if abs(speed) > 0.01:  # Only calculate if moving
            angular_z = speed * math.tan(steering) / self.dwa_params['wheelbase']
        else:
            angular_z = 0.0
            
        msg.angular.x = 0.0
        msg.angular.y = 0.0
        msg.angular.z = angular_z
        
        # 로그 출력 추가
        self.get_logger().info(f"Control: speed={speed:.2f} m/s, steering={steering:.2f} rad, angular_z={angular_z:.2f} rad/s")
        
        self.cmd_vel_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    try:
        node = DWAStanleyNode()
        rclpy.spin(node)
    except Exception as e:
        print(f"Error in DWA Stanley Node: {e}")
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main() 