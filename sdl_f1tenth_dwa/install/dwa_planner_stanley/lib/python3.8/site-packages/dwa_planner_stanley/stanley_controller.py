#!/usr/bin/env python3

import numpy as np
from scipy.interpolate import interp1d
import math

class StanleyController:
    """
    Stanley Controller for path tracking
    """
    def __init__(self, params=None, wheelbase=0.33, k_gain=2.5, k_soft=1.0, max_steering_angle=0.5, 
                 lookahead_distance=1.0, lookahead_points=5, 
                 target_speed=2.0, max_speed=8.0, min_speed=0.5, speed_lookahead=10,
                 path_interp_distance=0.1, max_steering_change_rate=0.3):
        """
        Initialize Stanley controller
        
        Args:
            params (dict): Parameter dictionary (overrides individual parameters)
            wheelbase (float): Vehicle wheelbase [m]
            k_gain (float): Cross track error gain
            k_soft (float): Softening gain
            max_steering_angle (float): Maximum steering angle [rad]
            lookahead_distance (float): Lookahead distance [m]
            lookahead_points (int): Number of lookahead points for path smoothing
            target_speed (float): Default target speed [m/s]
            max_speed (float): Maximum allowable speed [m/s]
            min_speed (float): Minimum allowable speed [m/s]
            speed_lookahead (int): Number of points to look ahead for speed planning
            path_interp_distance (float): Path interpolation distance [m]
            max_steering_change_rate (float): Maximum steering change rate [rad/s]
        """
        # If params dictionary is provided, use it to override default values
        if params is not None:
            self.wheelbase = params.get('wheelbase', wheelbase)
            self.k_gain = params.get('k_gain', k_gain)
            self.k_soft = params.get('k_soft', k_soft)
            self.max_steering_angle = params.get('max_steering_angle', max_steering_angle)
            self.lookahead_distance = params.get('lookahead_distance', lookahead_distance)
            self.lookahead_points = params.get('lookahead_points', lookahead_points)
            self.target_speed = params.get('target_speed', target_speed)
            self.max_speed = params.get('max_speed', max_speed)
            self.min_speed = params.get('min_speed', min_speed)
            self.speed_lookahead = params.get('speed_lookahead', speed_lookahead)
            self.path_interp_distance = params.get('path_interp_distance', path_interp_distance)
            self.max_steering_change_rate = params.get('max_steering_change_rate', max_steering_change_rate)
        else:
            self.wheelbase = wheelbase
            self.k_gain = k_gain
            self.k_soft = k_soft
            self.max_steering_angle = max_steering_angle
            self.lookahead_distance = lookahead_distance
            self.lookahead_points = lookahead_points
            self.target_speed = target_speed
            self.max_speed = max_speed
            self.min_speed = min_speed
            self.speed_lookahead = speed_lookahead
            self.path_interp_distance = path_interp_distance
            self.max_steering_change_rate = max_steering_change_rate
        
        # Initialize state variables
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.current_v = 0.0
        self.current_steering = 0.0
        self.last_steering = 0.0
        self.last_time = 0.0
        self.dt = 0.1  # Default dt if not provided
        
        # Path data
        self.path = None
        self.path_x = None
        self.path_y = None
        self.path_yaw = None
        self.interp_path = None
        self.interp_path_x = None
        self.interp_path_y = None
        self.interp_path_yaw = None
    
    def set_path(self, path):
        """
        Set reference path
        
        Args:
            path (np.ndarray): Path as numpy array with shape (N, 3) [x, y, yaw]
        """
        if path is None or len(path) < 2:
            return False
            
        self.path = path
        self.path_x = path[:, 0]
        self.path_y = path[:, 1]
        
        # Calculate path headings if not provided
        if path.shape[1] > 2:
            self.path_yaw = path[:, 2]
        else:
            self.path_yaw = np.zeros(len(self.path_x))
            for i in range(len(self.path_x) - 1):
                dx = self.path_x[i+1] - self.path_x[i]
                dy = self.path_y[i+1] - self.path_y[i]
                self.path_yaw[i] = math.atan2(dy, dx)
            self.path_yaw[-1] = self.path_yaw[-2]
        
        # Interpolate path for smoother tracking
        self._interpolate_path()
        return True
    
    def _interpolate_path(self):
        """
        Interpolate path for smoother tracking
        """
        if self.path is None or len(self.path) < 2:
            return
            
        # Calculate path length
        path_length = 0.0
        for i in range(len(self.path_x) - 1):
            dx = self.path_x[i+1] - self.path_x[i]
            dy = self.path_y[i+1] - self.path_y[i]
            path_length += math.sqrt(dx*dx + dy*dy)
        
        # Number of interpolation points
        n_points = max(int(path_length / self.path_interp_distance), len(self.path_x))
        
        # Create interpolators
        cumulative_dist = np.zeros(len(self.path_x))
        for i in range(1, len(self.path_x)):
            dx = self.path_x[i] - self.path_x[i-1]
            dy = self.path_y[i] - self.path_y[i-1]
            cumulative_dist[i] = cumulative_dist[i-1] + math.sqrt(dx*dx + dy*dy)
        
        # Create interpolation functions
        fx = interp1d(cumulative_dist, self.path_x, kind='linear')
        fy = interp1d(cumulative_dist, self.path_y, kind='linear')
        fyaw = interp1d(cumulative_dist, self.path_yaw, kind='linear')
        
        # Interpolate
        interp_s = np.linspace(0, cumulative_dist[-1], n_points)
        self.interp_path_x = fx(interp_s)
        self.interp_path_y = fy(interp_s)
        self.interp_path_yaw = fyaw(interp_s)
        
        # Create interpolated path
        self.interp_path = np.vstack((self.interp_path_x, self.interp_path_y, self.interp_path_yaw)).T
    
    def update_state(self, x, y, yaw, v, steering, time=None):
        """
        Update current vehicle state
        
        Args:
            x (float): Current x position [m]
            y (float): Current y position [m]
            yaw (float): Current yaw angle [rad]
            v (float): Current velocity [m/s]
            steering (float): Current steering angle [rad]
            time (float, optional): Current time [s]. If None, uses internal dt.
        """
        self.current_x = x
        self.current_y = y
        self.current_yaw = yaw
        self.current_v = v
        self.current_steering = steering
        
        # Calculate dt
        if time is not None:
            dt = time - self.last_time if self.last_time > 0 else self.dt
            self.last_time = time
        else:
            dt = self.dt
        
        # Apply max steering change rate limit
        if self.last_steering != 0.0:
            max_change = self.max_steering_change_rate * dt
            self.current_steering = np.clip(
                self.current_steering,
                self.last_steering - max_change,
                self.last_steering + max_change
            )
        
        self.last_steering = self.current_steering
    
    def _normalize_angle(self, angle):
        """
        Normalize angle to [-pi, pi]
        
        Args:
            angle (float): Angle [rad]
        
        Returns:
            float: Normalized angle [rad]
        """
        while angle > np.pi:
            angle -= 2.0 * np.pi
        while angle < -np.pi:
            angle += 2.0 * np.pi
        return angle
    
    def _find_nearest_point(self, x, y, lookahead=False):
        """
        Find nearest point on the path
        
        Args:
            x (float): Current x position [m]
            y (float): Current y position [m]
            lookahead (bool): Whether to consider lookahead distance
        
        Returns:
            int: Index of nearest point
            float: Distance to nearest point
        """
        if self.interp_path is None:
            return 0, 0.0
            
        # Calculate distance to each point
        dx = self.interp_path_x - x
        dy = self.interp_path_y - y
        dist = np.hypot(dx, dy)
        
        # Find nearest point
        idx = np.argmin(dist)
        min_dist = dist[idx]
        
        # Consider lookahead
        if lookahead and idx < len(self.interp_path_x) - 1:
            # Find first point beyond lookahead distance
            target_idx = idx
            lookahead_dist = self.lookahead_distance
            
            while target_idx < len(self.interp_path_x) - 1:
                target_idx += 1
                dx = self.interp_path_x[target_idx] - x
                dy = self.interp_path_y[target_idx] - y
                dist = math.sqrt(dx*dx + dy*dy)
                
                if dist >= lookahead_dist:
                    break
            
            idx = target_idx
        
        return idx, min_dist
    
    def calc_steering_control(self, dt):
        """
        Calculate steering control input using Stanley controller
        
        Args:
            dt (float): Time step [s]
        
        Returns:
            float: Steering angle [rad]
            int: Target point index
        """
        if self.interp_path is None or len(self.interp_path) == 0:
            return 0.0, 0
        
        # Find nearest point on the path
        nearest_idx, min_dist = self._find_nearest_point(self.current_x, self.current_y)
        
        # For lookahead, find target point ahead
        target_idx, _ = self._find_nearest_point(self.current_x, self.current_y, lookahead=True)
        
        # Transform path point to vehicle's coordinate system
        # Current position is the origin, current heading is 0 rad
        cos_yaw = math.cos(self.current_yaw)
        sin_yaw = math.sin(self.current_yaw)
        
        # Consider multiple points ahead for smoother tracking
        lookahead_idxs = []
        for i in range(self.lookahead_points):
            idx = min(target_idx + i, len(self.interp_path_x) - 1)
            lookahead_idxs.append(idx)
        
        # Average path angle and position over lookahead points
        path_yaw_sum = 0.0
        target_x_sum = 0.0
        target_y_sum = 0.0
        
        for idx in lookahead_idxs:
            target_x = self.interp_path_x[idx]
            target_y = self.interp_path_y[idx]
            path_yaw = self.interp_path_yaw[idx]
            
            target_x_sum += target_x
            target_y_sum += target_y
            path_yaw_sum += path_yaw
        
        target_x = target_x_sum / len(lookahead_idxs)
        target_y = target_y_sum / len(lookahead_idxs)
        path_yaw = path_yaw_sum / len(lookahead_idxs)
        
        # Calculate front axle position
        front_x = self.current_x + self.wheelbase * cos_yaw
        front_y = self.current_y + self.wheelbase * sin_yaw
        
        # Calculate cross track error at front axle
        dx = target_x - front_x
        dy = target_y - front_y
        
        # Calculate lateral error (perpendicular to the path)
        path_normal_x = -math.sin(path_yaw)
        path_normal_y = math.cos(path_yaw)
        
        cross_track_error = dx * path_normal_x + dy * path_normal_y
        
        # Heading error
        heading_error = self._normalize_angle(path_yaw - self.current_yaw)
        
        # Stanley control law
        # steering = heading_error + atan(k * crosstrack_error / (v + k_soft))
        cross_track_term = math.atan2(self.k_gain * cross_track_error, 
                                     self.current_v + self.k_soft)
        
        # Calculate steering angle
        steering_angle = heading_error + cross_track_term
        
        # Apply steering limits
        steering_angle = np.clip(steering_angle, -self.max_steering_angle, self.max_steering_angle)
        
        return steering_angle, target_idx
    
    def calc_target_speed(self, target_idx):
        """
        Calculate target speed based on path curvature
        
        Args:
            target_idx (int): Target point index
        
        Returns:
            float: Target speed [m/s]
        """
        if self.interp_path is None or len(self.interp_path) == 0:
            return self.target_speed
        
        # Look ahead for path curvature
        start_idx = target_idx
        end_idx = min(target_idx + self.speed_lookahead, len(self.interp_path_x) - 1)
        
        if end_idx <= start_idx:
            return self.target_speed
        
        # Calculate path curvature
        max_curvature = 0.0
        for i in range(start_idx, end_idx - 1):
            if i >= len(self.interp_path_yaw) - 1:
                continue
                
            # Approximate curvature from heading change
            yaw_change = abs(self._normalize_angle(self.interp_path_yaw[i+1] - self.interp_path_yaw[i]))
            dx = self.interp_path_x[i+1] - self.interp_path_x[i]
            dy = self.interp_path_y[i+1] - self.interp_path_y[i]
            ds = math.sqrt(dx*dx + dy*dy)
            
            if ds > 1e-6:  # Avoid division by zero
                curvature = yaw_change / ds
                if curvature > max_curvature:
                    max_curvature = curvature
        
        # Adjust speed based on curvature (higher curvature -> lower speed)
        if max_curvature > 0.0:
            # Simple model: v = k / sqrt(curvature)
            # Limit to reasonable bounds
            curvature_factor = 1.0 / math.sqrt(1.0 + 5.0 * max_curvature)
            target_speed = self.target_speed * curvature_factor
        else:
            target_speed = self.target_speed
        
        # Apply speed bounds
        target_speed = np.clip(target_speed, self.min_speed, self.max_speed)
        
        return target_speed
    
    def control(self, dt=None):
        """
        Calculate control inputs
        
        Args:
            dt (float, optional): Time step [s]. If None, uses internal dt.
            
        Returns:
            float: Steering angle [rad]
            float: Target speed [m/s]
        """
        if dt is None:
            dt = self.dt
            
        if self.interp_path is None or len(self.interp_path_x) < 2:
            return 0.0, self.target_speed
        
        # Find nearest point on path
        target_idx, target_dist = self._find_nearest_point(self.current_x, self.current_y, True)
        
        # Calculate steering angle
        steering, target_idx = self.calc_steering_control(dt)
        
        # Calculate target speed based on path curvature
        speed = self.calc_target_speed(target_idx)
        
        return steering, speed 