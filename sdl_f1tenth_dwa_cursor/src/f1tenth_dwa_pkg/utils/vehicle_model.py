#!/usr/bin/env python3

"""
F1TENTH 차량 모델 구현
"""

import numpy as np
import math


class VehicleModel:
    """
    F1TENTH 차량 키네마틱스 모델
    """
    
    def __init__(self, wheelbase=0.3302, max_steer=0.4189, max_speed=3.0, 
                 min_speed=0.5, max_accel=1.5, max_steer_rate=1.0):
        """
        차량 파라미터 초기화
        
        Args:
            wheelbase: 축간 거리 (m)
            max_steer: 최대 조향각 (rad)
            max_speed: 최대 속도 (m/s)
            min_speed: 최소 속도 (m/s)
            max_accel: 최대 가속도 (m/s^2)
            max_steer_rate: 최대 조향 속도 (rad/s)
        """
        self.wheelbase = wheelbase
        self.max_steer = max_steer
        self.min_steer = -max_steer
        self.max_speed = max_speed
        self.min_speed = min_speed
        self.max_accel = max_accel
        self.max_steer_rate = max_steer_rate
        
        # 현재 상태
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.steer = 0.0
    
    def reset(self, x=0.0, y=0.0, yaw=0.0, v=0.0, steer=0.0):
        """
        차량 상태 초기화
        
        Args:
            x: x 좌표 (m)
            y: y 좌표 (m)
            yaw: 방향 (rad)
            v: 속도 (m/s)
            steer: 조향각 (rad)
        """
        self.x = x
        self.y = y
        self.yaw = yaw
        self.v = v
        self.steer = steer
    
    def update(self, accel, steer_rate, dt):
        """
        차량 상태 업데이트
        
        Args:
            accel: 가속도 (m/s^2)
            steer_rate: 조향 속도 (rad/s)
            dt: 시간 간격 (s)
            
        Returns:
            업데이트된 차량 상태 [x, y, yaw, v]
        """
        # 제한된 입력 계산
        accel = np.clip(accel, -self.max_accel, self.max_accel)
        steer_rate = np.clip(steer_rate, -self.max_steer_rate, self.max_steer_rate)
        
        # 속도 및 조향각 업데이트
        self.v = np.clip(self.v + accel * dt, self.min_speed, self.max_speed)
        self.steer = np.clip(self.steer + steer_rate * dt, self.min_steer, self.max_steer)
        
        # 자전거 모델에 따른 위치 및 방향 업데이트
        turn_radius = self.wheelbase / math.tan(self.steer) if abs(self.steer) > 1e-4 else float('inf')
        
        if abs(turn_radius) > 1000.0:  # 직진에 가까운 경우
            self.x = self.x + self.v * math.cos(self.yaw) * dt
            self.y = self.y + self.v * math.sin(self.yaw) * dt
            self.yaw = self.yaw
        else:  # 회전하는 경우
            yaw_rate = self.v / turn_radius
            self.x = self.x + turn_radius * (math.sin(self.yaw + yaw_rate * dt) - math.sin(self.yaw))
            self.y = self.y + turn_radius * (math.cos(self.yaw) - math.cos(self.yaw + yaw_rate * dt))
            self.yaw = (self.yaw + yaw_rate * dt) % (2 * math.pi)
        
        return [self.x, self.y, self.yaw, self.v]
    
    def predict_trajectory(self, accel, steer_rate, predict_time, dt):
        """
        주어진 제어 입력에 따른 예상 궤적 계산
        
        Args:
            accel: 가속도 (m/s^2)
            steer_rate: 조향 속도 (rad/s)
            predict_time: 예측 시간 (s)
            dt: 시간 간격 (s)
            
        Returns:
            예상 궤적 (x, y, yaw, v)
        """
        # 현재 상태 저장
        x_current = self.x
        y_current = self.y
        yaw_current = self.yaw
        v_current = self.v
        steer_current = self.steer
        
        # 임시 차량 모델 생성
        temp_vehicle = VehicleModel(
            wheelbase=self.wheelbase,
            max_steer=self.max_steer,
            max_speed=self.max_speed,
            min_speed=self.min_speed,
            max_accel=self.max_accel,
            max_steer_rate=self.max_steer_rate
        )
        
        # 현재 상태로 초기화
        temp_vehicle.reset(x_current, y_current, yaw_current, v_current, steer_current)
        
        trajectory = []
        time = 0.0
        
        while time <= predict_time:
            # 차량 상태 업데이트
            state = temp_vehicle.update(accel, steer_rate, dt)
            trajectory.append(state)
            time += dt
        
        return np.array(trajectory) 