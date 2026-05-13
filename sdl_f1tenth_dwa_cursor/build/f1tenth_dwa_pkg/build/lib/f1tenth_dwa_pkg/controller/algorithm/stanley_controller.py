#!/usr/bin/env python3

"""
Stanley 경로 추종 컨트롤러 구현
"""

import math
import numpy as np


class StanleyController:
    """
    Stanley 컨트롤러 구현
    경로를 따라 이동하는 차량의 조향각을 계산합니다.
    """
    
    def __init__(self, config=None):
        """
        컨트롤러 초기화
        
        Args:
            config: 설정 파라미터 딕셔너리
        """
        # 기본 파라미터 설정
        self.k = 0.5  # 경로 오차에 대한 이득
        self.ks = 1.0  # 속도에 따른 이득 조절
        self.max_steering = 0.4189  # 최대 조향각 (radian)
        
        # 설정 값이 주어진 경우 업데이트
        if config:
            if 'k' in config:
                self.k = config['k']
            if 'ks' in config:
                self.ks = config['ks']
            if 'max_steering' in config:
                self.max_steering = config['max_steering']
    
    def compute_steering(self, x, y, yaw, v, target_x, target_y):
        """
        Stanley 알고리즘을 사용하여 조향각 계산
        
        Args:
            x: 현재 차량 x 위치
            y: 현재 차량 y 위치
            yaw: 현재 차량 방향 (radian)
            v: 현재 차량 속도 (m/s)
            target_x: 목표 지점 x 위치
            target_y: 목표 지점 y 위치
            
        Returns:
            계산된 조향각 (radian)
        """
        # 목표 지점에 대한 방향 계산
        target_yaw = math.atan2(target_y - y, target_x - x)
        
        # 방향 오차 계산
        heading_error = self._normalize_angle(target_yaw - yaw)
        
        # 횡방향 오차 계산 (목표 지점과의 수직 거리)
        front_axle_vec = [math.cos(yaw + math.pi/2), math.sin(yaw + math.pi/2)]
        crosstrack_error = np.dot([target_x - x, target_y - y], front_axle_vec)
        
        # 속도 기반 오차 보정 항
        crosstrack_steering = math.atan2(self.k * crosstrack_error, self.ks + v)
        
        # 최종 조향각 계산 = 방향 오차 + 횡방향 오차 보정
        steering_angle = heading_error + crosstrack_steering
        
        # 최대 조향각 제한
        steering_angle = max(min(steering_angle, self.max_steering), -self.max_steering)
        
        return steering_angle
    
    def _normalize_angle(self, angle):
        """
        각도를 -pi에서 pi 사이로 정규화
        
        Args:
            angle: 정규화할 각도 (radian)
            
        Returns:
            정규화된 각도 (radian)
        """
        while angle > math.pi:
            angle -= 2.0 * math.pi
            
        while angle < -math.pi:
            angle += 2.0 * math.pi
            
        return angle 