#!/usr/bin/env python3

"""
DWA(Dynamic Window Approach) 알고리즘의 핵심 함수 구현
이 모듈은 Cython 대신 순수 Python으로 구현되었습니다.
"""

import numpy as np
import math


def calc_dynamic_window(x, current_v, current_steering, min_v, max_v, min_steering, max_steering, 
                        max_accel, max_steering_rate, predict_time):
    """
    동적 윈도우 계산
    
    Args:
        x: 현재 상태 [x, y, yaw, v]
        current_v: 현재 속도 (m/s)
        current_steering: 현재 조향각 (rad)
        min_v: 최소 속도 (m/s)
        max_v: 최대 속도 (m/s)
        min_steering: 최소 조향각 (rad)
        max_steering: 최대 조향각 (rad)
        max_accel: 최대 가속도 (m/s^2)
        max_steering_rate: 최대 조향 속도 (rad/s)
        predict_time: 예측 시간 (s)
        
    Returns:
        동적 윈도우 [v_min, v_max, steering_min, steering_max]
    """
    # 속도 윈도우
    vs = [min_v, max_v, 
          current_v - max_accel * predict_time,
          current_v + max_accel * predict_time]
    
    # 조향각 윈도우
    steerings = [min_steering, max_steering, 
                 current_steering - max_steering_rate * predict_time,
                 current_steering + max_steering_rate * predict_time]
    
    # 동적 윈도우 계산
    v_min = max(vs[0], vs[2])
    v_max = min(vs[1], vs[3])
    steering_min = max(steerings[0], steerings[2])
    steering_max = min(steerings[1], steerings[3])
    
    return [v_min, v_max, steering_min, steering_max]


def calc_trajectory(x_init, v, steering, predict_time, dt, wheelbase, max_v, min_v):
    """
    주어진 속도와 조향각에 대한 궤적 계산
    
    Args:
        x_init: 초기 상태 [x, y, yaw, v]
        v: 속도 (m/s)
        steering: 조향각 (rad)
        predict_time: 예측 시간 (s)
        dt: 시간 간격 (s)
        wheelbase: 축간 거리 (m)
        max_v: 최대 속도 (m/s)
        min_v: 최소 속도 (m/s)
        
    Returns:
        궤적 배열 [[x, y, yaw, v], ...]
    """
    trajectory = np.array([x_init])
    time = 0.0
    x = np.array(x_init)
    
    # 속도 제한
    v = max(min(v, max_v), min_v)
    
    while time <= predict_time:
        # 자전거 모델 적용
        x = update_state(x, v, steering, dt, wheelbase)
        trajectory = np.vstack((trajectory, x))
        time += dt
        
    return trajectory


def update_state(x, v, steering, dt, wheelbase):
    """
    자전거 모델로 상태 업데이트
    
    Args:
        x: 현재 상태 [x, y, yaw, v]
        v: 속도 (m/s)
        steering: 조향각 (rad)
        dt: 시간 간격 (s)
        wheelbase: 축간 거리 (m)
        
    Returns:
        업데이트된 상태 [x, y, yaw, v]
    """
    # 새로운 상태 배열 생성
    x_new = np.array(x)
    
    # 조향각이 작은 경우 수치적 안정성을 위해 직진으로 처리
    if abs(steering) < 1e-4:
        x_new[0] = x[0] + v * math.cos(x[2]) * dt
        x_new[1] = x[1] + v * math.sin(x[2]) * dt
        x_new[2] = x[2]
    else:
        # 회전 반경 계산
        turn_radius = wheelbase / math.tan(steering)
        # 각속도 계산
        yaw_rate = v / turn_radius
        
        x_new[0] = x[0] + turn_radius * (math.sin(x[2] + yaw_rate * dt) - math.sin(x[2]))
        x_new[1] = x[1] + turn_radius * (math.cos(x[2]) - math.cos(x[2] + yaw_rate * dt))
        x_new[2] = (x[2] + yaw_rate * dt) % (2 * math.pi)
    
    # 속도는 그대로 유지
    x_new[3] = v
    
    return x_new


def calc_to_goal_cost(trajectory, goal):
    """
    목표 지점까지의 비용 계산
    
    Args:
        trajectory: 궤적 배열 [[x, y, yaw, v], ...]
        goal: 목표 지점 [x, y]
        
    Returns:
        목표 지점까지의 비용
    """
    # 궤적의 마지막 위치
    last_pos = trajectory[-1, :2]
    
    # 목표 지점까지의 거리
    dx = last_pos[0] - goal[0]
    dy = last_pos[1] - goal[1]
    goal_dist = math.sqrt(dx*dx + dy*dy)
    
    # 거리를 기반으로 비용 계산 (거리가 클수록 비용이 큼)
    cost = goal_dist
    
    return cost


def calc_speed_cost(v, max_v):
    """
    속도에 대한 비용 계산 (속도가 빠를수록 비용이 낮음)
    
    Args:
        v: 속도 (m/s)
        max_v: 최대 속도 (m/s)
        
    Returns:
        속도에 대한 비용
    """
    # 속도가 최대에 가까울수록 비용이 낮아짐
    cost = max_v - v
    
    return cost


def calc_obstacle_cost(trajectory, obstacles, safety_radius):
    """
    장애물에 대한 비용 계산
    
    Args:
        trajectory: 궤적 배열 [[x, y, yaw, v], ...]
        obstacles: 장애물 위치 배열 [[x1, y1], [x2, y2], ...]
        safety_radius: 안전 반경 (m)
        
    Returns:
        장애물에 대한 비용 (충돌 위험이 클수록 큰 값)
    """
    # 장애물이 없는 경우
    if obstacles.size == 0:
        return 0.0
    
    # 궤적의 위치 부분만 추출 (x, y)
    trajectory_pos = trajectory[:, :2]
    
    # 모든 궤적 점과 모든 장애물 간의 최소 거리 계산
    min_dist = float('inf')
    
    for traj_point in trajectory_pos:
        for obs in obstacles:
            # 장애물까지의 거리
            dx = traj_point[0] - obs[0]
            dy = traj_point[1] - obs[1]
            dist = math.sqrt(dx*dx + dy*dy)
            
            # 최소 거리 갱신
            if dist < min_dist:
                min_dist = dist
    
    # 안전 반경보다 작으면 큰 비용, 아니면 거리에 반비례하는 비용
    if min_dist <= safety_radius:
        cost = float('inf')
    else:
        cost = 1.0 / (min_dist - safety_radius)
    
    return cost 