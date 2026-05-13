#!/usr/bin/env python3

"""
샘플 경로 생성 스크립트
이 스크립트는 F1TENTH DWA 컨트롤러 테스트를 위한 샘플 경로를 생성합니다.
"""

import numpy as np
import os

def create_circular_path(radius=5.0, points=200):
    """
    원형 경로 생성
    
    Args:
        radius: 원의 반지름 (미터)
        points: 경로 포인트 수
    
    Returns:
        Nx2 배열의 경로 포인트 (x, y)
    """
    theta = np.linspace(0, 2 * np.pi, points)
    x = radius * np.cos(theta)
    y = radius * np.sin(theta)
    path = np.column_stack((x, y))
    return path

def create_figure_eight_path(size=5.0, points=200):
    """
    8자 경로 생성
    
    Args:
        size: 8자 크기 (미터)
        points: 경로 포인트 수
    
    Returns:
        Nx2 배열의 경로 포인트 (x, y)
    """
    t = np.linspace(0, 2 * np.pi, points)
    x = size * np.sin(t)
    y = size * np.sin(t) * np.cos(t)
    path = np.column_stack((x, y))
    return path

def create_sine_path(length=20.0, amplitude=2.0, periods=3, points=200):
    """
    사인파 경로 생성
    
    Args:
        length: 경로 길이 (미터)
        amplitude: 사인파 진폭 (미터)
        periods: 사인파 주기 수
        points: 경로 포인트 수
    
    Returns:
        Nx2 배열의 경로 포인트 (x, y)
    """
    x = np.linspace(0, length, points)
    y = amplitude * np.sin(2 * np.pi * periods * x / length)
    path = np.column_stack((x, y))
    return path

def main():
    # 경로 선택 (원형, 8자, 사인파)
    # path = create_circular_path()
    # path = create_figure_eight_path()
    path = create_sine_path()
    
    # 저장 경로 지정
    save_dir = 'src/f1tenth_dwa_pkg/paths'
    save_path = os.path.join(save_dir, 'sample_path.npy')
    
    # 디렉토리 확인 및 생성
    os.makedirs(save_dir, exist_ok=True)
    
    # NumPy 배열 저장
    np.save(save_path, path)
    print(f"샘플 경로가 {save_path}에 저장되었습니다. 포인트 수: {len(path)}")

if __name__ == '__main__':
    main() 