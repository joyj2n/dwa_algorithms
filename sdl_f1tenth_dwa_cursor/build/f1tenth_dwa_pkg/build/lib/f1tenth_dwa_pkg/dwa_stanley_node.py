#!/usr/bin/env python3

"""
F1TENTH DWA-Stanley 컨트롤러 ROS 2 노드
Dynamic Window Approach 및 Stanley 제어기를 구현한 ROS 2 노드
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
import numpy as np
import os
import yaml
import math
import time
from pathlib import Path

# ROS 2 메시지 타입
from geometry_msgs.msg import PoseStamped, TwistStamped
from visualization_msgs.msg import MarkerArray, Marker
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Path
from std_msgs.msg import ColorRGBA

# 컨트롤러 모듈 임포트
from f1tenth_dwa_pkg.controller.algorithm.dwa_controller import DWAController
from f1tenth_dwa_pkg.controller.algorithm.stanley_controller import StanleyController
from f1tenth_dwa_pkg.utils.laser_scan_helper import LaserScanHelper
from f1tenth_dwa_pkg.utils.vehicle_model import VehicleModel
from f1tenth_dwa_pkg.utils.visualization import Visualization


class DWAStanleyNode(Node):
    """
    DWA Stanley Controller Node
    
    This node implements a control pipeline using DWA and Stanley controllers.
    """
    
    def __init__(self):
        """Initialize the node, publishers, subscribers, and controllers."""
        super().__init__('dwa_stanley_controller')
        
        # QoS 프로파일 설정
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # 파라미터 로드 및 초기화
        self.declare_parameters()
        self.load_parameters()
        
        # 컨트롤러 초기화
        self.dwa_controller = DWAController(config=self.dwa_config)
        self.stanley_controller = StanleyController(config=self.stanley_config)
        
        # 레이저 스캔 헬퍼 초기화
        self.laser_helper = LaserScanHelper()
        
        # 차량 모델 초기화
        self.vehicle_model = VehicleModel(
            wheelbase=self.vehicle_config['wheelbase'],
            max_steer=self.vehicle_config['max_steer'],
            max_speed=self.vehicle_config['max_speed'],
            min_speed=self.vehicle_config['min_speed'],
            max_accel=self.vehicle_config['max_accel'],
            max_steer_rate=self.vehicle_config['max_steer_rate']
        )
        
        # 시각화 모듈 초기화
        self.visualizer = Visualization(self)
        
        # 상태 변수 초기화
        self.current_pose = None
        self.current_yaw = None
        self.current_velocity = None
        self.current_steering = 0.0
        self.obstacles = []
        self.global_path = None
        self.local_path = None
        self.closest_idx = 0
        self.control_mode = "dwa"  # "dwa" or "stanley"
        
        # 글로벌 경로 로드
        self.load_global_path()
        
        # 타이머 콜백 설정
        timer_period = 0.1  # 10Hz
        self.timer = self.create_timer(timer_period, self.timer_callback)
        
        # 서브스크라이버 설정
        self.pose_sub = self.create_subscription(
            PoseStamped,
            '/vehicle/pose',
            self.pose_callback,
            qos_profile
        )
        
        self.velocity_sub = self.create_subscription(
            TwistStamped,
            '/vehicle/velocity',
            self.velocity_callback,
            qos_profile
        )
        
        self.laser_scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.laser_scan_callback,
            qos_profile
        )
        
        # 퍼블리셔 설정
        self.cmd_vel_pub = self.create_publisher(
            TwistStamped,
            '/vehicle/cmd_vel',
            qos_profile
        )
        
        self.global_path_pub = self.create_publisher(
            Path,
            '/planning/global_path',
            qos_profile
        )
        
        self.local_path_pub = self.create_publisher(
            Path,
            '/planning/local_path',
            qos_profile
        )
        
        self.trajectory_markers_pub = self.create_publisher(
            MarkerArray,
            '/planning/trajectories',
            qos_profile
        )
        
        # 초기화 완료 메시지
        self.get_logger().info('DWA Stanley Controller Node initialized')
    
    def declare_parameters(self):
        """Declare node parameters."""
        from rcl_interfaces.msg import ParameterDescriptor, ParameterType
        
        # 파라미터 디스크립터 생성
        param_descriptor = ParameterDescriptor(
            type=ParameterType.PARAMETER_STRING,
            description='Configuration parameter'
        )
        
        # DWA 파라미터 선언
        self.declare_parameter('dwa.max_speed', 3.0, param_descriptor)
        self.declare_parameter('dwa.min_speed', 0.5, param_descriptor)
        self.declare_parameter('dwa.max_accel', 1.5, param_descriptor)
        self.declare_parameter('dwa.max_steering_angle', 0.4189, param_descriptor)
        self.declare_parameter('dwa.max_steering_rate', 1.0, param_descriptor)
        self.declare_parameter('dwa.predict_time', 1.5, param_descriptor)
        self.declare_parameter('dwa.dt', 0.1, param_descriptor)
        self.declare_parameter('dwa.weight_to_goal', 0.7, param_descriptor)
        self.declare_parameter('dwa.weight_speed', 0.2, param_descriptor)
        self.declare_parameter('dwa.weight_obstacle', 1.0, param_descriptor)
        
        # Stanley 파라미터 선언
        self.declare_parameter('stanley.k', 0.5, param_descriptor)
        self.declare_parameter('stanley.ks', 1.0, param_descriptor)
        self.declare_parameter('stanley.max_steering', 0.4189, param_descriptor)
        
        # 차량 파라미터 선언
        self.declare_parameter('vehicle.wheelbase', 0.3302, param_descriptor)
        self.declare_parameter('vehicle.max_steer', 0.4189, param_descriptor)
        self.declare_parameter('vehicle.max_speed', 3.0, param_descriptor)
        self.declare_parameter('vehicle.min_speed', 0.5, param_descriptor)
        self.declare_parameter('vehicle.max_accel', 1.5, param_descriptor)
        self.declare_parameter('vehicle.max_steer_rate', 1.0, param_descriptor)
        
        # 경로 파라미터
        self.declare_parameter('path.file_path', '', param_descriptor)
    
    def load_parameters(self):
        """Load parameters from ROS parameter server."""
        # DWA 파라미터 로드
        self.dwa_config = {
            'max_speed_ms': self.get_parameter('dwa.max_speed').value,
            'min_speed_ms': self.get_parameter('dwa.min_speed').value,
            'max_accel_ms': self.get_parameter('dwa.max_accel').value,
            'max_steering_rad': self.get_parameter('dwa.max_steering_angle').value,
            'max_steering_rate_rad': self.get_parameter('dwa.max_steering_rate').value,
            'predict_time': self.get_parameter('dwa.predict_time').value,
            'dt': self.get_parameter('dwa.dt').value,
            'weight_to_goal': self.get_parameter('dwa.weight_to_goal').value,
            'weight_speed': self.get_parameter('dwa.weight_speed').value,
            'weight_obstacle': self.get_parameter('dwa.weight_obstacle').value,
        }
        
        # Stanley 파라미터 로드
        self.stanley_config = {
            'k': self.get_parameter('stanley.k').value,
            'ks': self.get_parameter('stanley.ks').value,
            'max_steering': self.get_parameter('stanley.max_steering').value,
        }
        
        # 차량 파라미터 로드
        self.vehicle_config = {
            'wheelbase': self.get_parameter('vehicle.wheelbase').value,
            'max_steer': self.get_parameter('vehicle.max_steer').value,
            'max_speed': self.get_parameter('vehicle.max_speed').value,
            'min_speed': self.get_parameter('vehicle.min_speed').value,
            'max_accel': self.get_parameter('vehicle.max_accel').value,
            'max_steer_rate': self.get_parameter('vehicle.max_steer_rate').value,
        }
        
        # 경로 파라미터 로드
        self.path_file = self.get_parameter('path.file_path').value
    
    def load_global_path(self):
        """Load global path from file."""
        # 패키지 경로 가져오기
        package_dir = Path(get_package_share_directory('f1tenth_dwa_pkg'))
        
        # 경로 파일이 지정되지 않은 경우 기본 경로 사용
        if not self.path_file:
            self.path_file = str(package_dir / 'paths' / 'sample_path.npy')
        
        self.get_logger().info(f'Loading global path from: {self.path_file}')
        
        try:
            # 경로 로드
            self.global_path = np.load(self.path_file)
            self.get_logger().info(f'Global path loaded with {len(self.global_path)} points')
            
            # 경로 퍼블리시
            path_msg = self.visualizer.create_path_message(self.global_path)
            self.global_path_pub.publish(path_msg)
        except Exception as e:
            self.get_logger().error(f'Failed to load global path: {e}')
            self.global_path = None
    
    def pose_callback(self, msg):
        """Process pose messages."""
        # 현재 위치 업데이트
        self.current_pose = [msg.pose.position.x, msg.pose.position.y]
        
        # 현재 방향(yaw) 계산
        qx = msg.pose.orientation.x
        qy = msg.pose.orientation.y
        qz = msg.pose.orientation.z
        qw = msg.pose.orientation.w
        
        # 쿼터니언에서 오일러 각도(yaw) 추출
        siny_cosp = 2 * (qw * qz + qx * qy)
        cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)
    
    def velocity_callback(self, msg):
        """Process velocity messages."""
        # 현재 속도 업데이트 (선형 속도의 크기)
        vx = msg.twist.linear.x
        vy = msg.twist.linear.y
        self.current_velocity = math.sqrt(vx**2 + vy**2)
    
    def laser_scan_callback(self, msg):
        """Process laser scan messages."""
        # 레이저 스캔 데이터에서 장애물 추출
        if self.current_pose is not None and self.current_yaw is not None:
            self.obstacles = self.laser_helper.extract_obstacles(
                msg, 
                self.current_pose, 
                self.current_yaw
            )
    
    def timer_callback(self):
        """Main control loop."""
        # 필요한 데이터가 없으면 종료
        if (self.current_pose is None or 
            self.current_yaw is None or 
            self.current_velocity is None or
            self.global_path is None):
            return
        
        # 가장 가까운 웨이포인트 찾기
        self.closest_idx = self.dwa_controller.find_closest_waypoint(
            self.current_pose[0], 
            self.current_pose[1], 
            self.global_path
        )
        
        # DWA 컨트롤러 업데이트
        self.dwa_controller.update(
            self.current_pose,
            self.current_yaw,
            self.current_velocity,
            self.current_steering,
            self.global_path,
            self.closest_idx,
            self.obstacles
        )
        
        # DWA 컨트롤러 실행
        _, best_trajectory, all_trajectories = self.dwa_controller.run_step()
        
        # 최적 경로 추출
        if len(best_trajectory) > 0:
            self.local_path = best_trajectory[:, :2]  # x, y 좌표만 추출
        
        # Stanley 컨트롤러 업데이트 및 실행
        target_speed = 2.0  # 목표 속도
        if len(best_trajectory) > 0:
            # 로컬 경로에서 목표 지점 설정
            target_idx = min(5, len(self.local_path) - 1)
            target_x, target_y = self.local_path[target_idx]
            
            # Stanley 컨트롤러로 조향각 계산
            self.current_steering = self.stanley_controller.compute_steering(
                self.current_pose[0],
                self.current_pose[1],
                self.current_yaw,
                self.current_velocity,
                target_x,
                target_y
            )
        
        # 명령 메시지 생성 및 발행
        cmd_vel_msg = TwistStamped()
        cmd_vel_msg.header.stamp = self.get_clock().now().to_msg()
        cmd_vel_msg.header.frame_id = "base_link"
        cmd_vel_msg.twist.linear.x = target_speed
        cmd_vel_msg.twist.angular.z = self.current_steering
        self.cmd_vel_pub.publish(cmd_vel_msg)
        
        # 시각화
        self.visualize_data(best_trajectory, all_trajectories)
    
    def visualize_data(self, best_trajectory, all_trajectories):
        """Visualize controller data."""
        # 글로벌 경로 시각화
        global_path_msg = self.visualizer.create_path_message(self.global_path)
        self.global_path_pub.publish(global_path_msg)
        
        # 로컬 경로 시각화 (최적 경로)
        if self.local_path is not None and len(self.local_path) > 0:
            local_path_msg = self.visualizer.create_path_message(self.local_path)
            self.local_path_pub.publish(local_path_msg)
        
        # 모든 후보 경로 시각화
        trajectories_marker_array = self.visualizer.create_trajectory_markers(
            all_trajectories,
            best_trajectory
        )
        self.trajectory_markers_pub.publish(trajectories_marker_array)


def main(args=None):
    """Main function."""
    rclpy.init(args=args)
    
    dwa_stanley_node = DWAStanleyNode()
    
    try:
        rclpy.spin(dwa_stanley_node)
    except KeyboardInterrupt:
        pass
    finally:
        dwa_stanley_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    from ament_index_python.packages import get_package_share_directory
    main() 