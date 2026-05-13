# distutils: language = c
# cython: language_level=3, boundscheck=False, wraparound=False, cdivision=True

import numpy as np
cimport numpy as np
from libc.math cimport sin, cos, atan2, fabs, sqrt, M_PI

# DWA 파라미터
cdef double MAX_SPEED = 5.0  # 최대 속도 [m/s]
cdef double MIN_SPEED = 0.0  # 최소 속도 [m/s]
cdef double MAX_ACCEL = 5.0  # 최대 가속도 [m/s²]
cdef double MAX_DYAW_RATE = 2.0  # 최대 각속도 [rad/s]
cdef double HEADING_COST_GAIN = 0.8  # 방향 비용 가중치
cdef double VELOCITY_COST_GAIN = 0.3  # 속도 비용 가중치
cdef double OBSTACLE_COST_GAIN = 1.5  # 장애물 비용 가중치
cdef double PATH_COST_GAIN = 0.8  # 경로 비용 가중치
cdef double DT = 0.1  # 시간 간격 [s]
cdef double PREDICT_TIME = 2.0  # 예측 시간 [s]

# 순수 C 함수로 구현된 DWA 알고리즘
def dwa_control(double x, double y, double yaw, double v, double w,
               np.ndarray[double, ndim=2] global_path, double goal_x, double goal_y,
               np.ndarray[double, ndim=1] laser_ranges, np.ndarray[double, ndim=1] laser_angles,
               double min_range):
    """
    DWA(Dynamic Window Approach) 제어 알고리즘
    최적의 속도와 각속도를 반환합니다.
    """
    cdef double vs_min, vs_max, ws_min, ws_max
    cdef double best_v = 0.0
    cdef double best_w = 0.0
    cdef double min_cost = 1e10
    
    # 동적 윈도우 계산
    vs_min = max(MIN_SPEED, v - MAX_ACCEL * DT)
    vs_max = min(MAX_SPEED, v + MAX_ACCEL * DT)
    ws_min = max(-MAX_DYAW_RATE, w - MAX_DYAW_RATE * DT)
    ws_max = min(MAX_DYAW_RATE, w + MAX_DYAW_RATE * DT)
    
    # 샘플링 해상도
    cdef double v_resolution = 0.1
    cdef double w_resolution = 0.1
    
    # 시뮬레이션 스텝 수
    cdef int n_steps = int(PREDICT_TIME / DT)
    
    # 변수 선언
    cdef double v_tmp, w_tmp, x_pred, y_pred, yaw_pred
    cdef double x_traj, y_traj, yaw_traj
    cdef double obstacle_cost, heading_cost, velocity_cost, path_cost, final_cost
    cdef int step, i
    cdef int collision
    
    cdef int global_path_len = global_path.shape[0]
    cdef int laser_len = laser_ranges.shape[0]
    
    # 샘플 속도에 대해 반복
    v_tmp = vs_min
    while v_tmp <= vs_max:
        w_tmp = ws_min
        while w_tmp <= ws_max:
            # 궤적 초기화
            x_pred = x
            y_pred = y
            yaw_pred = yaw
            obstacle_cost = 0
            collision = 0
            
            # 궤적 시뮬레이션
            for step in range(n_steps):
                # 운동 모델
                x_pred = x_pred + v_tmp * cos(yaw_pred) * DT
                y_pred = y_pred + v_tmp * sin(yaw_pred) * DT
                yaw_pred = yaw_pred + w_tmp * DT
                
                # 장애물 검사
                cdef double min_dist = 100.0
                for i in range(laser_len):
                    cdef double angle = laser_angles[i] + yaw
                    cdef double r_x = x_pred + laser_ranges[i] * cos(angle)
                    cdef double r_y = y_pred + laser_ranges[i] * sin(angle)
                    cdef double dist = sqrt((r_x - x_pred)**2 + (r_y - y_pred)**2)
                    
                    if dist < min_dist:
                        min_dist = dist
                
                # 충돌 비용 계산
                if min_dist < 0.2:  # 충돌 임계값
                    collision = 1
                    break
                elif min_dist < 1.0:
                    obstacle_cost += 1.0 / min_dist
            
            # 충돌 시 스킵
            if collision:
                w_tmp += w_resolution
                continue
            
            # 헤딩 비용 계산 (목표와의 각도 차이)
            cdef double goal_angle = atan2(goal_y - y_pred, goal_x - x_pred)
            heading_cost = fabs(goal_angle - yaw_pred)
            if heading_cost > M_PI:
                heading_cost = 2 * M_PI - heading_cost
            
            # 속도 비용 계산 (최대 속도에 가까울수록 비용 낮음)
            velocity_cost = MAX_SPEED - v_tmp
            
            # 경로 비용 계산 (전역 경로와의 최소 거리)
            cdef double min_path_dist = 1e10
            for i in range(global_path_len):
                cdef double dx = global_path[i, 0] - x_pred
                cdef double dy = global_path[i, 1] - y_pred
                cdef double dist = sqrt(dx*dx + dy*dy)
                if dist < min_path_dist:
                    min_path_dist = dist
            path_cost = min_path_dist
            
            # 최종 비용 계산
            final_cost = (HEADING_COST_GAIN * heading_cost +
                          VELOCITY_COST_GAIN * velocity_cost +
                          OBSTACLE_COST_GAIN * obstacle_cost / n_steps +
                          PATH_COST_GAIN * path_cost)
            
            # 최적 제어 값 갱신
            if final_cost < min_cost:
                min_cost = final_cost
                best_v = v_tmp
                best_w = w_tmp
            
            w_tmp += w_resolution
        v_tmp += v_resolution
    
    return best_v, best_w