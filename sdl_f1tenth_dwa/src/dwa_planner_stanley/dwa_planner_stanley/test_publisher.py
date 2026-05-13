#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Quaternion
import tf_transformations


class TestPublisher(Node):
    """테스트를 위한 포즈 발행 노드"""
    
    def __init__(self):
        super().__init__('test_publisher')
        
        # 포즈 발행자 생성
        self.pose_pub = self.create_publisher(PoseStamped, '/pf/viz/inferred_pose', 10)
        
        # 타이머 생성
        self.timer = self.create_timer(0.1, self.timer_callback)
        
        # 초기 위치 및 시간 설정
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.v = 1.0  # 속도 [m/s]
        self.time = 0.0
        
        self.get_logger().info('Test Publisher Node started')
    
    def timer_callback(self):
        """타이머 콜백 함수"""
        # 시간 업데이트
        self.time += 0.1
        
        # 원형 경로를 따라 이동 (반지름 5m)
        radius = 5.0
        angular_velocity = self.v / radius
        
        # 위치 업데이트
        self.theta = angular_velocity * self.time
        self.x = radius * math.cos(self.theta)
        self.y = radius * math.sin(self.theta)
        
        # PoseStamped 메시지 생성
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        
        # 위치 설정
        msg.pose.position.x = self.x
        msg.pose.position.y = self.y
        msg.pose.position.z = 0.0
        
        # 방향 설정 (쿼터니언으로 변환)
        q = tf_transformations.quaternion_from_euler(0, 0, self.theta + math.pi/2)  # 진행 방향을 바라보도록 +90도
        msg.pose.orientation = Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])
        
        # 포즈 발행
        self.pose_pub.publish(msg)
        
        # 로그 출력
        self.get_logger().info(f'Published pose: x={self.x:.2f}, y={self.y:.2f}, theta={self.theta:.2f}, v={self.v:.2f}')


def main(args=None):
    rclpy.init(args=args)
    node = TestPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main() 