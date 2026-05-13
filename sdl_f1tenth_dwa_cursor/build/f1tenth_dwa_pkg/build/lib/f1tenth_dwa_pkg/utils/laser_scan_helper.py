#!/usr/bin/env python3

"""
레이저 스캔 데이터 처리 유틸리티
"""

import numpy as np
import math


class LaserScanHelper:
    """
    레이저 스캔 데이터를 처리하는 헬퍼 클래스
    """
    
    def __init__(self):
        """초기화"""
        self.max_range = 10.0
        self.min_range = 0.1
    
    def extract_obstacles(self, scan, current_pose, current_yaw):
        """
        레이저 스캔 데이터에서 장애물 추출
        
        Args:
            scan: 레이저 스캔 메시지
            current_pose: 현재 위치 [x, y]
            current_yaw: 현재 방향 (라디안)
            
        Returns:
            장애물 위치 리스트 [[x1, y1], [x2, y2], ...]
        """
        # 레이저 스캔 범위 확인
        angle_min = scan.angle_min
        angle_max = scan.angle_max
        angle_increment = scan.angle_increment
        ranges = scan.ranges
        
        obstacles = []
        
        # 스캔 데이터 처리
        for i, r in enumerate(ranges):
            # 유효한 범위인지 확인
            if r < self.min_range or r > self.max_range or not np.isfinite(r):
                continue
            
            # 각도 계산
            angle = angle_min + i * angle_increment
            
            # 로컬 좌표계에서 장애물 위치 계산
            local_x = r * math.cos(angle)
            local_y = r * math.sin(angle)
            
            # 로컬에서 글로벌 좌표계로 변환
            global_x = current_pose[0] + local_x * math.cos(current_yaw) - local_y * math.sin(current_yaw)
            global_y = current_pose[1] + local_x * math.sin(current_yaw) + local_y * math.cos(current_yaw)
            
            obstacles.append([global_x, global_y])
        
        return obstacles 