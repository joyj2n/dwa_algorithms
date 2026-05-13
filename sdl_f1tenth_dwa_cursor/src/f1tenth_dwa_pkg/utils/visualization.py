#!/usr/bin/env python3

"""
경로 및 궤적 시각화 유틸리티
"""

import numpy as np
from nav_msgs.msg import Path
from visualization_msgs.msg import MarkerArray, Marker
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import ColorRGBA


class Visualization:
    """
    경로 및 궤적 시각화를 위한 유틸리티 클래스
    """
    
    def __init__(self, node):
        """
        초기화
        
        Args:
            node: ROS 노드 객체
        """
        self.node = node
    
    def create_path_message(self, path_points):
        """
        경로 포인트를 Path 메시지로 변환
        
        Args:
            path_points: Nx2 배열의 경로 포인트 (x, y)
            
        Returns:
            Path 메시지
        """
        path_msg = Path()
        path_msg.header.stamp = self.node.get_clock().now().to_msg()
        path_msg.header.frame_id = "map"
        
        for x, y in path_points:
            pose = PoseStamped()
            pose.header.stamp = self.node.get_clock().now().to_msg()
            pose.header.frame_id = "map"
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = 0.0
            pose.pose.orientation.x = 0.0
            pose.pose.orientation.y = 0.0
            pose.pose.orientation.z = 0.0
            pose.pose.orientation.w = 1.0
            
            path_msg.poses.append(pose)
        
        return path_msg
    
    def create_trajectory_markers(self, trajectories, best_trajectory=None):
        """
        궤적을 마커 배열로 변환
        
        Args:
            trajectories: 궤적 리스트 [(trajectory, cost), ...]
            best_trajectory: 최적 궤적
            
        Returns:
            MarkerArray 메시지
        """
        marker_array = MarkerArray()
        
        # 색상 설정
        normal_color = ColorRGBA(r=0.7, g=0.7, b=0.7, a=0.4)  # 일반 궤적
        best_color = ColorRGBA(r=0.0, g=0.8, b=0.2, a=1.0)    # 최적 궤적
        
        # 모든 궤적에 대한 마커 생성
        for i, (traj, cost) in enumerate(trajectories):
            marker = Marker()
            marker.header.stamp = self.node.get_clock().now().to_msg()
            marker.header.frame_id = "map"
            marker.ns = "trajectories"
            marker.id = i
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.scale.x = 0.02  # 선 두께
            
            # 색상 설정 (최적 궤적인 경우 다른 색상)
            is_best = False
            if best_trajectory is not None and np.array_equal(traj, best_trajectory):
                marker.color = best_color
                is_best = True
            else:
                marker.color = normal_color
            
            # 궤적 포인트 추가
            for x, y, _, _ in traj:
                point = Point()
                point.x = float(x)
                point.y = float(y)
                point.z = 0.0
                marker.points.append(point)
            
            # 마커 배열에 추가
            marker_array.markers.append(marker)
            
            # 최적 궤적인 경우 포인트 마커도 추가
            if is_best:
                point_marker = Marker()
                point_marker.header.stamp = self.node.get_clock().now().to_msg()
                point_marker.header.frame_id = "map"
                point_marker.ns = "trajectory_points"
                point_marker.id = 1000  # 고유 ID
                point_marker.type = Marker.POINTS
                point_marker.action = Marker.ADD
                point_marker.scale.x = 0.1  # 포인트 크기
                point_marker.scale.y = 0.1
                point_marker.color = best_color
                
                # 궤적 포인트 추가
                for x, y, _, _ in traj:
                    point = Point()
                    point.x = float(x)
                    point.y = float(y)
                    point.z = 0.0
                    point_marker.points.append(point)
                
                marker_array.markers.append(point_marker)
        
        return marker_array 