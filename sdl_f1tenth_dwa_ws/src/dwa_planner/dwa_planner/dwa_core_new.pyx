# cython: language_level=3
# cython: boundscheck=False, wraparound=False, nonecheck=False, cdivision=True

import numpy as np
cimport numpy as np
from libc.math cimport sin, cos, atan2, fabs, sqrt, M_PI

# Make sure NumPy is initialized
np.import_array()

# DWA 파라미터
cdef double MAX_SPEED = 5.0  # 최대 속도 [m/s]
cdef double MIN_SPEED = 0.0  # 최소 속도 [m/s]
cdef double MAX_ACCEL = 5.0  # 최대 가속도 [m/s²]
cdef double MAX_DYAW_RATE = 2.0  # 최대 각속도 [rad/s]
cdef double MAX_DELTA = 0.6  # 최대 조향각 [rad]
cdef double VEHICLE_LENGTH = 0.3  # 차량 길이 [m]
cdef double VEHICLE_WIDTH = 0.2  # 차량 폭 [m]
cdef double HEADING_COST_GAIN = 0.8  # 방향 비용 가중치
cdef double VELOCITY_COST_GAIN = 0.3  # 속도 비용 가중치
cdef double OBSTACLE_COST_GAIN = 1.5  # 장애물 비용 가중치
cdef double PATH_COST_GAIN = 0.8  # 경로 비용 가중치
cdef double DT = 0.1  # 시간 간격 [s]
cdef double PREDICT_TIME = 2.0  # 예측 시간 [s]

# 동적 윈도우 계산
cdef tuple calculate_dynamic_window(double v, double w):
    """동적 윈도우 계산"""
    cdef double Vs_min = max(MIN_SPEED, v - MAX_ACCEL * DT)
    cdef double Vs_max = min(MAX_SPEED, v + MAX_ACCEL * DT)
    cdef double Vw_min = max(-MAX_DYAW_RATE, w - MAX_DYAW_RATE * DT)
    cdef double Vw_max = min(MAX_DYAW_RATE, w + MAX_DYAW_RATE * DT)
    
    return Vs_min, Vs_max, Vw_min, Vw_max

# 상태 전파 모델
cdef tuple motion(double x, double y, double yaw, double v, double w):
    """상태 전파 모델"""
    cdef double x_next = x + v * cos(yaw) * DT
    cdef double y_next = y + v * sin(yaw) * DT
    cdef double yaw_next = yaw + w * DT
    
    return x_next, y_next, yaw_next

# 장애물 비용 계산
cdef double calc_obstacle_cost(double x, double y, double yaw, double[:] laser_ranges, double[:] laser_angles, double min_range):
    """라이다 스캔 데이터로부터 장애물 비용 계산"""
    cdef int i
    cdef double angle, r_x, r_y, dist
    cdef double min_dist = 100.0
    cdef int n_ranges = laser_ranges.shape[0]
    
    for i in range(n_ranges):
        if laser_ranges[i] < min_range:
            angle = laser_angles[i] + yaw
            r_x = x + laser_ranges[i] * cos(angle)
            r_y = y + laser_ranges[i] * sin(angle)
            dist = sqrt((r_x - x)**2 + (r_y - y)**2)
            
            if dist < min_dist:
                min_dist = dist
    
    # 장애물 가까울수록 높은 비용, 멀수록 낮은 비용
    if min_dist < 0.2:  # 충돌 임계값
        return float('inf')
    elif min_dist < 1.0:
        return 1.0 / min_dist
    else:
        return 0.0

# 방향 비용 계산
cdef double calc_heading_cost(double x, double y, double goal_x, double goal_y, double theta):
    """방향 비용 계산 - 목표를 향한 방향성"""
    cdef double goal_angle = atan2(goal_y - y, goal_x - x)
    cdef double heading_error = fabs(goal_angle - theta)
    
    # [0, pi] 범위로 정규화
    if heading_error > M_PI:
        heading_error = 2.0 * M_PI - heading_error
    
    return heading_error

# 속도 비용 계산
cdef double calc_velocity_cost(double v):
    """속도 비용 계산 - 높은 속도 보상"""
    return MAX_SPEED - v

# 경로 비용 계산
cdef double calc_path_cost(double x, double y, double[:, :] global_path):
    """경로 비용 계산 - 전역 경로와의 거리"""
    cdef int i
    cdef double min_dist = float('inf')
    cdef double dist
    cdef int path_length = global_path.shape[0]
    
    for i in range(path_length):
        dist = sqrt((global_path[i, 0] - x)**2 + (global_path[i, 1] - y)**2)
        if dist < min_dist:
            min_dist = dist
    
    return min_dist

# DWA 알고리즘 핵심
def dwa_control(double x, double y, double yaw, double v, double w,
               double[:, :] global_path, double goal_x, double goal_y,
               double[:] laser_ranges, double[:] laser_angles,
               double min_range):
    """DWA 제어 알고리즘 - 최적 제어 값 계산"""
    
    # 동적 윈도우 계산
    cdef tuple dw = calculate_dynamic_window(v, w)
    cdef double Vs_min = dw[0]
    cdef double Vs_max = dw[1]
    cdef double Vw_min = dw[2]
    cdef double Vw_max = dw[3]
    
    cdef double min_cost = float('inf')
    cdef double best_v = 0.0
    cdef double best_w = 0.0
    cdef double x_pred, y_pred, yaw_pred
    cdef double heading_cost, velocity_cost, obstacle_cost, path_cost, final_cost
    cdef int step
    cdef int n_steps = int(PREDICT_TIME / DT)
    
    # 속도 샘플링 해상도
    cdef double v_resolution = 0.1
    cdef double w_resolution = 0.1
    
    cdef double v_tmp, w_tmp
    
    # 동적 윈도우에서 속도 샘플링
    v_tmp = Vs_min
    while v_tmp <= Vs_max:
        w_tmp = Vw_min
        while w_tmp <= Vw_max:
            # 초기 위치
            x_pred = x
            y_pred = y
            yaw_pred = yaw
            
            # 비용 초기화
            heading_cost = 0.0
            velocity_cost = 0.0
            obstacle_cost = 0.0
            path_cost = 0.0
            
            # 충돌 플래그
            collision = False
            
            # 궤적 시뮬레이션
            for step in range(n_steps):
                # 운동 모델
                x_pred, y_pred, yaw_pred = motion(x_pred, y_pred, yaw_pred, v_tmp, w_tmp)
                
                # 장애물 비용 누적
                obstacle_cost += calc_obstacle_cost(x_pred, y_pred, yaw_pred, laser_ranges, laser_angles, min_range)
                
                # 충돌 감지
                if obstacle_cost >= float('inf'):
                    collision = True
                    break
            
            # 충돌 시 스킵
            if collision:
                w_tmp += w_resolution
                continue
            
            # 최종 위치에서 비용 계산
            heading_cost = calc_heading_cost(x_pred, y_pred, goal_x, goal_y, yaw_pred)
            velocity_cost = calc_velocity_cost(v_tmp)
            path_cost = calc_path_cost(x_pred, y_pred, global_path)
            
            # 최종 비용 계산
            final_cost = (HEADING_COST_GAIN * heading_cost +
                         VELOCITY_COST_GAIN * velocity_cost +
                         OBSTACLE_COST_GAIN * obstacle_cost / n_steps +
                         PATH_COST_GAIN * path_cost)
            
            # 최적 궤적 갱신
            if final_cost < min_cost:
                min_cost = final_cost
                best_v = v_tmp
                best_w = w_tmp
            
            w_tmp += w_resolution
        v_tmp += v_resolution
    
    # 최적 제어 값 반환
    return best_v, best_w