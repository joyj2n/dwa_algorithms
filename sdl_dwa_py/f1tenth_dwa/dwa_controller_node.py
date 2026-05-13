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
F1TENTH DWA Controller Node

Usage:
  1. First build the Cython extension:
     $ python3 setup.py build_ext --inplace
  
  2. Then run the controller with a path file:
     $ python3 dwa_controller_node.py path_file.npy
     
  3. Optional: Specify a custom config file:
     $ python3 dwa_controller_node.py path_file.npy --config custom_config.yaml

Make sure ROS2 and F1TENTH simulator are running before starting this controller.
"""

import rclpy
from rclpy.node import Node
from tf_transformations import euler_from_quaternion
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped, Point
from visualization_msgs.msg import Marker, MarkerArray
import numpy as np
import argparse
import os
import yaml
import time
import sys
import signal
import threading
from datetime import datetime

# 타임아웃 클래스 추가
class TimeoutError(Exception):
    pass

def timeout_handler(signum, frame):
    raise TimeoutError("Function call timed out")

# Cython 함수 호출에 타임아웃을 적용하기 위한 함수
def run_with_timeout(func, args=(), kwargs={}, timeout_duration=2):
    result = [None]
    error = [None]
    
    def target():
        try:
            result[0] = func(*args, **kwargs)
        except Exception as e:
            error[0] = e
    
    thread = threading.Thread(target=target)
    thread.daemon = True
    try:
        thread.start()
        thread.join(timeout_duration)
        if thread.is_alive():
            raise TimeoutError(f"Function {func.__name__} timed out after {timeout_duration} seconds")
        if error[0]:
            raise error[0]
        return result[0]
    except TimeoutError:
        print(f"WARNING: Function {func.__name__} timed out, returning default values")
        return None

# Add the dwa_algorithm directory to the path to import DWA core
sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'dwa_algorithm'))
import dwa_core


class DWAController(Node):
    def __init__(self, config_path):
        super().__init__('dwa_controller_node')
        
        # 종료 플래그 초기화
        self.shutdown_requested = False
        
        # SIGINT 핸들러 설정 (Ctrl+C)
        signal.signal(signal.SIGINT, self.signal_handler)
        signal.signal(signal.SIGTERM, self.signal_handler)
        
        # Load configuration from YAML file
        self.load_config(config_path)
        
        # ============ Subscriber ============
        self.odom_sub = self.create_subscription(
                                 Odometry,
                                 '/pf/pose/odom',
                                 self.odom_callback,
                                 10)
        
        self.scan_sub = self.create_subscription(
                                 LaserScan,
                                 '/scan',
                                 self.scan_callback,
                                 10)

        # =========== Publisher ============
        self.control_cmd_pub = self.create_publisher(
                                    AckermannDriveStamped,
                                    "/drive",
                                    10)
        
        self.global_path_pub = self.create_publisher(
                                    Path,
                                    '/global_path',
                                    10)
        
        self.optimal_traj_pub = self.create_publisher(
                                    Marker,
                                    '/optimal_trajectory',
                                    10)
        
        self.candidate_traj_pub = self.create_publisher(
                                    MarkerArray,
                                    '/candidate_trajectories',
                                    10)

        # =========== Timer ============
        # 성능 이슈로 인해 타이머 주기를 조정 (조금 더 낮은 빈도로 실행)
        timer_period = self.params['timer_period'] * 2.0  # 원래 주기의 두 배 (더 낮은 주파수)
        self.timer = self.create_timer(timer_period, self.timer_callback)
        
        # 경로 발행을 위한 별도의 타이머 (높은 빈도로 발행)
        self.path_timer = self.create_timer(0.5, self.path_publish_timer_callback)

        # ============ variables ============
        self.current_x = None    # current x position of the vehicle
        self.current_y = None    # current y position of the vehicle
        self.current_yaw = None  # current yaw orientation of the vehicle
        self.current_v = None    # current velocity of the vehicle
        self.prev_t = None       # previous timestamp
        self.obstacles = None    # obstacle points from laser scan
        
        # [path]
        self.global_path = None
        
        # Initialize DWA controller
        self.dwa_controller = dwa_core.DWAController(
            look_ahead_point=self.params['lookahead_wp'],
            max_speed_ms=self.params['max_speed_ms'],
            min_speed_ms=self.params['min_speed_ms'],
            max_accel_ms=self.params['max_accel_ms'],
            max_steering_rad=self.params['max_steering_rad'],
            min_steering_rad=self.params['min_steering_rad'],
            max_steering_rate_rad=self.params['max_steering_rate_rad'],
            wheelbase=self.params['wheelbase'],
            num_speed_sample=self.params['num_speed_sample'],
            num_steering_sample=self.params['num_steering_sample'],
            predict_time=self.params['predict_time'],
            dt=self.params['dt'],
            weight_to_goal=self.params['weight_to_goal'],
            weight_speed=self.params['weight_speed'],
            weight_obstacle=self.params['weight_obstacle'],
            steer_window_rad=self.params['steer_window_rad'],
            velocity_window_ms=self.params['velocity_window_ms'],
            grid_size=self.params['grid_size'],
            grid_forward_range=self.params['grid_forward_range'],
            grid_backward_range=self.params['grid_backward_range'],
            grid_side_range=self.params['grid_side_range']
        )
        
        # Performance metrics
        self.total_cte = 0.0     # total cross-track error
        self.elapsed_time = 0.0  # elapsed time until goal
        
        self.get_logger().info('DWA Controller initialized')

    def load_config(self, config_path):
        """Load configuration parameters from YAML file"""
        with open(config_path, 'r') as file:
            self.params = yaml.safe_load(file)
            
        # Convert degrees to radians where needed
        self.params['max_steering_rad'] = np.deg2rad(self.params['max_steering_deg'])
        self.params['min_steering_rad'] = np.deg2rad(self.params['min_steering_deg'])
        self.params['max_steering_rate_rad'] = np.deg2rad(self.params['max_steering_rate_deg'])
        self.params['steer_window_rad'] = np.deg2rad(self.params['steer_window_deg'])
        
        # Convert km/h to m/s for velocity parameters
        self.params['max_speed_ms'] = self.params['max_speed_kmh'] * 1000 / 3600
        self.params['min_speed_ms'] = self.params['min_speed_kmh'] * 1000 / 3600
        self.params['max_accel_ms'] = self.params['max_accel_kmh'] * 1000 / 3600
        self.params['velocity_window_ms'] = self.params['velocity_window_kmh'] * 1000 / 3600
        
        self.get_logger().info(f"Configuration loaded from {config_path}")

    def odom_callback(self, msg):
        """Callback function for odometry data"""
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        v = np.sqrt(vx**2 + vy**2)  # m/s

        self.current_v = v
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

        # Quaternion to Euler conversion
        orientation_list = [msg.pose.pose.orientation.x,
                            msg.pose.pose.orientation.y,
                            msg.pose.pose.orientation.z,
                            msg.pose.pose.orientation.w]
        _, _, self.current_yaw = euler_from_quaternion(orientation_list)

    def scan_callback(self, msg):
        """Callback function for laser scan data"""
        ranges = np.array(msg.ranges)
        
        # 정확한 각도 배열 생성
        angle_count = len(msg.ranges)
        angles = np.linspace(msg.angle_min, msg.angle_max, angle_count)
        
        # Filter out invalid measurements (inf, nan, zero)
        valid_indices = np.isfinite(ranges) & (ranges > 0) & (ranges < msg.range_max)
        valid_ranges = ranges[valid_indices]
        valid_angles = angles[valid_indices]
        
        # Convert polar coordinates to Cartesian
        x_points = valid_ranges * np.cos(valid_angles)
        y_points = valid_ranges * np.sin(valid_angles)
        
        # Filter to only consider obstacles within a certain range
        max_obstacle_range = self.params['max_obstacle_range']
        obstacles_in_range = (x_points**2 + y_points**2) <= max_obstacle_range**2
        
        # Store obstacles in vehicle coordinates
        self.obstacles = np.column_stack((x_points[obstacles_in_range], y_points[obstacles_in_range]))

    def path_publish_timer_callback(self):
        """Regularly publish path data for visualization"""
        self.publish_global_path()
        
        # If we have a best trajectory, publish it too
        if hasattr(self, 'best_trajectory') and self.best_trajectory is not None:
            self.publish_trajectories(self.best_trajectory, self.all_trajectories)

    def signal_handler(self, sig, frame):
        """Handle SIGINT (Ctrl+C) and SIGTERM signals"""
        self.get_logger().info('Shutdown signal received, cleaning up...')
        self.shutdown_requested = True
        # 안전한 종료를 위해 컨트롤 명령 중지
        self.publish_stop_command()
        # ROS2 셧다운
        rclpy.shutdown()
    
    def publish_stop_command(self):
        """Emergency stop command"""
        try:
            control_msg = AckermannDriveStamped()
            control_msg.header.stamp = self.get_clock().now().to_msg()
            control_msg.drive.speed = 0.0
            control_msg.drive.steering_angle = 0.0
            self.control_cmd_pub.publish(control_msg)
            self.get_logger().info('Emergency stop command sent')
        except Exception as e:
            self.get_logger().error(f'Failed to publish stop command: {e}')

    def timer_callback(self):
        """Main control loop function"""
        # 종료 요청됐으면 바로 리턴
        if self.shutdown_requested:
            return
            
        try:
            current_x = self.current_x
            current_y = self.current_y
            current_yaw = self.current_yaw
            current_v = self.current_v
            current_t = self.get_clock().now().nanoseconds * 1e-9

            if current_x is not None and current_y is not None and current_yaw is not None and current_v is not None and self.global_path is not None:
                dt = current_t - self.prev_t if self.prev_t is not None else 0.1
                
                # Update DWA controller state
                try:
                    self.dwa_controller.update(
                        current_pose=[current_x, current_y],
                        current_yaw=current_yaw,
                        current_v=current_v,
                        current_steering=0.0,
                        global_path=self.global_path,
                        closest_wp_idx=self.get_closest_waypoint(self.global_path, current_x, current_y),
                        obstacles=self.obstacles
                    )
                    
                    # Cython 함수 호출에 타임아웃 적용
                    result = run_with_timeout(
                        self.dwa_controller.run_step_with_trajectories,
                        timeout_duration=1.0  # 1초 타임아웃
                    )
                    
                    if result is None:
                        # 타임아웃 발생 시 안전 모드
                        v_target = 0.0
                        steering_angle = 0.0
                        self.get_logger().warn('DWA calculation timed out, using safe defaults')
                    else:
                        v_target, steering_angle, best_trajectory, all_trajectories, costs = result
                        
                        # Store trajectories for visualization
                        self.best_trajectory = best_trajectory
                        self.all_trajectories = all_trajectories
                    
                except Exception as e:
                    # 예외 발생 시 안전 모드
                    self.get_logger().error(f'Error in DWA calculation: {e}')
                    v_target = 0.0
                    steering_angle = 0.0
                
                # 나머지 코드는 동일하게 유지
                # ...
                
                # Check if we've reached the end of the path
                terminal_idx = len(self.global_path) - 1
                closest_wp_idx = self.get_closest_waypoint(self.global_path, current_x, current_y)
                
                if closest_wp_idx >= terminal_idx - self.params['lookahead_wp']:
                    # We're near the end of the path, stop
                    control_msg = AckermannDriveStamped()
                    control_msg.header.stamp = self.get_clock().now().to_msg()
                    control_msg.drive.speed = 0.0  # m/s
                    control_msg.drive.steering_angle = 0.0  # rad
                    control_msg.drive.steering_angle_velocity = 0.5  # rad/s
                    self.control_cmd_pub.publish(control_msg)

                    self.get_logger().info('=================================================')
                    self.get_logger().info('Global path tracking completed')
                    self.get_logger().info(f'Total CTE: {self.total_cte:.2f}m, Elapsed time: {self.elapsed_time:.2f}s')
                    
                    # Shutdown the node (안전하게 종료)
                    self.publish_stop_command()
                    rclpy.shutdown()
                else:
                    # Publish control command
                    control_msg = AckermannDriveStamped()
                    control_msg.header.stamp = self.get_clock().now().to_msg()
                    control_msg.drive.speed = v_target  # m/s
                    control_msg.drive.steering_angle = steering_angle  # rad
                    control_msg.drive.steering_angle_velocity = 0.5  # rad/s
                    self.control_cmd_pub.publish(control_msg)
                    
                    # Calculate CTE for metrics
                    closest_point = self.global_path[closest_wp_idx]
                    cte = np.sqrt((current_x - closest_point[0])**2 + (current_y - closest_point[1])**2)
                    
                    # Log information (간소화된 로깅)
                    if int(current_t) % 3 == 0:  # 3초마다 로그 출력 (로그 출력 빈도 감소)
                        self.get_logger().info('=================================================')
                        self.get_logger().info(f'Control: Speed={v_target:.2f}m/s, Steering={np.rad2deg(steering_angle):.2f}deg')
                        self.get_logger().info(f'Update rate: {1/dt:.2f}Hz')
                    
                    # Update metrics
                    self.total_cte += cte
                    self.elapsed_time += dt
                
                self.prev_t = current_t
            else:
                if int(self.get_clock().now().nanoseconds * 1e-9) % 5 == 0:  # 5초마다 로그 출력
                    self.get_logger().info('Waiting for sensor data and global path')
        except Exception as e:
            self.get_logger().error(f'Error in timer_callback: {e}')
            # 예외 발생 시 안전 모드로 전환
            self.publish_stop_command()

    def get_closest_waypoint(self, global_path, current_x, current_y):
        """Find the index of the closest waypoint in the global path"""
        min_dist = float('inf')
        closest_wp_idx = 0

        for i in range(len(global_path)):
            dist = np.sqrt((current_x - global_path[i, 0])**2 + (current_y - global_path[i, 1])**2)
            if dist < min_dist:
                min_dist = dist
                closest_wp_idx = i

        return closest_wp_idx

    def normalize_angle(self, angle):
        """Normalize angle to [-pi, pi]"""
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi
        return angle

    def publish_global_path(self):
        """Publish the global path for visualization in RViz2"""
        if self.global_path is not None:
            path_msg = Path()
            path_msg.header.stamp = self.get_clock().now().to_msg()
            path_msg.header.frame_id = 'map'  # F1TENTH의 맵 프레임 사용

            poses = []
            for i in range(len(self.global_path)):
                pose = PoseStamped()
                pose.header = path_msg.header
                pose.pose.position.x = float(self.global_path[i, 0])
                pose.pose.position.y = float(self.global_path[i, 1])
                pose.pose.position.z = 0.0 

                # 경로 방향 계산 (인접한 두 점 사이의 방향)
                if i < len(self.global_path) - 1:
                    dx = self.global_path[i+1, 0] - self.global_path[i, 0]
                    dy = self.global_path[i+1, 1] - self.global_path[i, 1]
                    yaw = np.arctan2(dy, dx)
                    
                    # 쿼터니언으로 변환 (간단히 z축 회전만 고려)
                    pose.pose.orientation.x = 0.0
                    pose.pose.orientation.y = 0.0
                    pose.pose.orientation.z = np.sin(yaw/2.0)
                    pose.pose.orientation.w = np.cos(yaw/2.0)
                else:
                    # 마지막 점은 이전 방향을 유지
                    pose.pose.orientation.x = 0.0
                    pose.pose.orientation.y = 0.0
                    pose.pose.orientation.z = 0.0
                    pose.pose.orientation.w = 1.0

                poses.append(pose)
            
            path_msg.poses = poses
            self.global_path_pub.publish(path_msg)
            
            # 로깅은 주석 처리 (과도한 로깅 방지)
            # self.get_logger().info('Published global path')
        else:
            self.get_logger().warn('Global path is not loaded')

    def publish_trajectories(self, best_trajectory, all_trajectories):
        """Publish trajectories for visualization in RViz2"""
        # Publish optimal trajectory
        if best_trajectory is not None:
            marker = Marker()
            marker.header.frame_id = "map"  # F1TENTH의 맵 프레임 사용
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "optimal_trajectory"
            marker.id = 0
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.05  # Line width
            marker.color.a = 1.0
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            
            for i in range(len(best_trajectory)):
                point = Point()
                point.x = best_trajectory[i, 0]
                point.y = best_trajectory[i, 1]
                point.z = 0.0
                marker.points.append(point)
                
            self.optimal_traj_pub.publish(marker)
        
        # Publish candidate trajectories (최대 30개만 시각화)
        if all_trajectories and len(all_trajectories) > 0:
            marker_array = MarkerArray()
            
            max_trajectories = min(30, len(all_trajectories))  # 최대 30개 트래젝토리만 표시
            step = max(1, len(all_trajectories) // max_trajectories)  # 균등하게 샘플링
            
            for i in range(0, len(all_trajectories), step):
                if len(marker_array.markers) >= max_trajectories:
                    break
                    
                trajectory = all_trajectories[i]
                marker = Marker()
                marker.header.frame_id = "map"  # F1TENTH의 맵 프레임 사용
                marker.header.stamp = self.get_clock().now().to_msg()
                marker.ns = "candidate_trajectories"
                marker.id = i
                marker.type = Marker.LINE_STRIP
                marker.action = Marker.ADD
                marker.scale.x = 0.02  # Line width
                marker.color.a = 0.3
                marker.color.r = 0.0
                marker.color.g = 0.0
                marker.color.b = 1.0
                
                for j in range(len(trajectory)):
                    point = Point()
                    point.x = trajectory[j, 0]
                    point.y = trajectory[j, 1]
                    point.z = 0.0
                    marker.points.append(point)
                    
                marker_array.markers.append(marker)
                
            self.candidate_traj_pub.publish(marker_array)


def main(args=None):
    # 전역 시그널 핸들러 설정
    def global_signal_handler(sig, frame):
        print("Shutdown signal received at global level, exiting...")
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(0)
        
    signal.signal(signal.SIGINT, global_signal_handler)
    signal.signal(signal.SIGTERM, global_signal_handler)
    
    try:
        rclpy.init(args=args)
        
        # Parse command line arguments
        parser = argparse.ArgumentParser(description='DWA Controller for F1TENTH')
        parser.add_argument('npy_file', type=str, help='Path to the global_path.npy file')
        parser.add_argument('--config', type=str, default='config/dwa_params.yaml', 
                            help='Path to configuration YAML file')
        args = parser.parse_args()
        
        # Create node with config file
        node = DWAController(args.config)
        
        # Load global path from NPY file
        node.global_path = np.load(args.npy_file)
        node.publish_global_path()
        
        # Spin node with timeout for safety
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            print("KeyboardInterrupt received, shutting down...")
        except Exception as e:
            print(f"Error during execution: {e}")
        finally:
            # Clean up
            node.publish_stop_command()
            node.destroy_node()
            rclpy.shutdown()
    except Exception as e:
        print(f"Critical error: {e}")
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(1)


if __name__ == '__main__':
    main() 