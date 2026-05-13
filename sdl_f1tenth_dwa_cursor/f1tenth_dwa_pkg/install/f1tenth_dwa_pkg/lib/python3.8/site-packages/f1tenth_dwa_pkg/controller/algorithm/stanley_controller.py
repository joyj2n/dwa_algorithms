#!/usr/bin/env python3

"""
Stanley Controller Implementation for F1TENTH
This module provides a Stanley controller for path tracking.
"""

import numpy as np
from scipy.spatial import cKDTree

class StanleyController:
    """
    Stanley Controller for F1TENTH
    Implements the Stanley controller for path tracking.
    """
    
    def __init__(self, config=None):
        """
        Initialize the Stanley controller with configuration parameters
        
        Args:
            config: Dictionary containing configuration parameters
        """
        # Default parameters
        self.k_path = 1.0              # Path tracking gain
        self.k_velocity = 0.5          # Velocity tracking gain
        self.wheelbase = 0.3302        # Wheelbase of the vehicle (m)
        self.max_steering = 0.4189     # Maximum steering angle (rad)
        self.min_steering = -0.4189    # Minimum steering angle (rad)
        self.max_steering_rate = 1.0   # Maximum steering rate (rad/s)
        self.lookahead_distance = 1.0  # Lookahead distance (m)
        self.lookahead_time = 0.5      # Lookahead time (s)
        self.steering_smoothing = 0.5  # Steering smoothing factor (0-1)
        self.speed_smoothing = 0.5     # Speed smoothing factor (0-1)
        
        # State variables
        self.current_x = None
        self.current_y = None
        self.current_yaw = None
        self.current_v = None
        self.current_steering = None
        self.global_path = None
        self.closest_wp_idx = None
        self.prev_steering = 0.0
        
        # Override defaults with provided config
        if config:
            for key, value in config.items():
                if hasattr(self, key):
                    setattr(self, key, value)
    
    def update(self, current_pose, current_yaw, current_v, current_steering, 
               global_path, closest_wp_idx):
        """
        Update the controller state with current information
        
        Args:
            current_pose: Current pose [x, y]
            current_yaw: Current yaw angle (rad)
            current_v: Current velocity (m/s)
            current_steering: Current steering angle (rad)
            global_path: Global path as array of [x, y] points
            closest_wp_idx: Index of closest waypoint in global path
        """
        self.current_x = current_pose[0]
        self.current_y = current_pose[1]
        self.current_yaw = current_yaw
        self.current_v = current_v
        self.current_steering = current_steering
        self.global_path = global_path
        self.closest_wp_idx = closest_wp_idx
    
    def run_step(self, target_speed):
        """
        Run one step of the Stanley controller
        
        Args:
            target_speed: Target speed (m/s)
            
        Returns:
            Tuple of (steering_angle, speed)
        """
        # Check if controller is properly initialized
        if (self.current_x is None or self.current_y is None or
            self.current_yaw is None or self.current_v is None or
            self.current_steering is None or self.global_path is None or
            self.closest_wp_idx is None):
            return 0.0, 0.0
        
        # Calculate steering angle using Stanley controller
        steering = self._stanley_control(target_speed)
        
        # Calculate speed - simple proportional control
        speed = target_speed
        
        # Apply smoothing
        if self.prev_steering is not None:
            steering = (1 - self.steering_smoothing) * steering + self.steering_smoothing * self.prev_steering
        
        # Save previous steering
        self.prev_steering = steering
        
        return steering, speed
    
    def _stanley_control(self, target_speed):
        """
        Calculate steering angle using Stanley control law
        
        Args:
            target_speed: Target speed (m/s)
            
        Returns:
            Steering angle (rad)
        """
        # Find target point on path
        path_idx = self._find_target_path_id()
        
        if path_idx >= len(self.global_path) - 1:
            path_idx = len(self.global_path) - 2
            
        # Calculate path heading
        path_x = self.global_path[path_idx:path_idx + 2, 0]
        path_y = self.global_path[path_idx:path_idx + 2, 1]
        
        # Path angle
        path_angle = np.arctan2(path_y[1] - path_y[0], path_x[1] - path_x[0])
        
        # Heading error
        heading_error = self._normalize_angle(path_angle - self.current_yaw)
        
        # Get front axle position
        front_x = self.current_x + self.wheelbase * np.cos(self.current_yaw)
        front_y = self.current_y + self.wheelbase * np.sin(self.current_yaw)
        
        # Find nearest point on path to front axle
        min_dist = float('inf')
        min_idx = self.closest_wp_idx
        
        # Search for closest point on path to front axle
        for i in range(max(0, self.closest_wp_idx - 10), min(len(self.global_path), self.closest_wp_idx + 20)):
            dist = np.hypot(self.global_path[i, 0] - front_x, self.global_path[i, 1] - front_y)
            if dist < min_dist:
                min_dist = dist
                min_idx = i
        
        # Calculate crosstrack error
        front_axle_vec = [-np.sin(path_angle), np.cos(path_angle)]
        
        # Vector from nearest point to front axle
        dx = front_x - self.global_path[min_idx, 0]
        dy = front_y - self.global_path[min_idx, 1]
        
        # Crosstrack error (negative if vehicle is on the right of the path)
        crosstrack_error = np.dot([dx, dy], front_axle_vec)
        
        # Calculate cross track steering
        crosstrack_steering = np.arctan2(self.k_path * crosstrack_error, self.k_velocity + self.current_v)
        
        # Calculate steering angle
        steering_angle = heading_error + crosstrack_steering
        
        # Apply steering limits
        steering_angle = max(min(steering_angle, self.max_steering), self.min_steering)
        
        # Apply steering rate limits
        if self.prev_steering is not None:
            max_steering_diff = self.max_steering_rate * 0.1  # Assuming 0.1s control interval
            steering_diff = steering_angle - self.prev_steering
            
            if steering_diff > max_steering_diff:
                steering_angle = self.prev_steering + max_steering_diff
            elif steering_diff < -max_steering_diff:
                steering_angle = self.prev_steering - max_steering_diff
        
        return steering_angle
    
    def _find_target_path_id(self):
        """
        Find target point index on path based on lookahead distance
        
        Returns:
            Target point index
        """
        # Calculate lookahead distance based on speed
        lookahead = self.lookahead_distance + self.current_v * self.lookahead_time
        
        # Calculate cumulative distance along path from closest point
        dist_from_closest = 0.0
        target_idx = self.closest_wp_idx
        
        for i in range(self.closest_wp_idx, len(self.global_path) - 1):
            dist = np.hypot(
                self.global_path[i + 1, 0] - self.global_path[i, 0],
                self.global_path[i + 1, 1] - self.global_path[i, 1]
            )
            dist_from_closest += dist
            
            if dist_from_closest >= lookahead:
                target_idx = i
                break
        
        return target_idx
    
    def _normalize_angle(self, angle):
        """
        Normalize angle to [-pi, pi]
        
        Args:
            angle: Angle to normalize (rad)
            
        Returns:
            Normalized angle (rad)
        """
        while angle > np.pi:
            angle -= 2.0 * np.pi
        while angle < -np.pi:
            angle += 2.0 * np.pi
        return angle
    
    def find_closest_waypoint(self, x, y, global_path):
        """
        Find closest waypoint in global path
        
        Args:
            x: Current x position
            y: Current y position
            global_path: Global path as array of [x, y] points
            
        Returns:
            Index of closest waypoint
        """
        # Use KD-Tree for efficient nearest neighbor search
        tree = cKDTree(global_path)
        _, idx = tree.query([x, y])
        return idx 