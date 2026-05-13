#!/usr/bin/env python3

# Copyright (c) 2024 System Dynamics Lab (SDL) at Pusan National University
# , South Korea (PNU)
# SDL Homepage, see <https://sites.google.com/view/sysdyn/home?authuser=0>
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.
# 
# Professor : Seunghun Baek
# Authors   : Jaewoon Lee (M.S student at SDL), email: jaewoon99@pusan.ac.kr
#             Jaewon Lee  (M.S student at SDL), email: risiowon@pusan.ac.kr

"""
Python-only implementation of DWA for fallback when Cython module is not compiled.
This is a simplified version with less features and lower performance.
"""

import numpy as np
from scipy.spatial import cKDTree
import time

class DWAController:
    """Dynamic Window Approach controller for vehicle path planning and control (Python version)"""
    
    def __init__(self, look_ahead_point,
                 max_speed_ms, min_speed_ms, max_accel_ms,
                 max_steering_rad, min_steering_rad, max_steering_rate_rad,
                 wheelbase, num_speed_sample, num_steering_sample,
                 predict_time, dt, weight_to_goal, weight_speed, weight_obstacle,
                 steer_window_rad, velocity_window_ms, grid_size,
                 grid_forward_range, grid_backward_range, grid_side_range):
        """Initialize DWA controller with configuration parameters"""
        # Store parameters
        self.look_ahead_point = look_ahead_point
        self.max_speed_ms = max_speed_ms
        self.min_speed_ms = min_speed_ms
        self.max_accel_ms = max_accel_ms
        self.max_steering_rad = max_steering_rad
        self.min_steering_rad = min_steering_rad
        self.max_steering_rate_rad = max_steering_rate_rad
        self.wheelbase = wheelbase
        self.num_speed_sample = num_speed_sample
        self.num_steering_sample = num_steering_sample
        self.predict_time = predict_time
        self.dt = dt
        self.weight_to_goal = weight_to_goal
        self.weight_speed = weight_speed
        self.weight_obstacle = weight_obstacle
        self.weight_smooth = 1.0
        self.steer_window_rad = steer_window_rad
        self.velocity_window_ms = velocity_window_ms
        self.grid_size = grid_size
        self.grid_forward_range = grid_forward_range
        self.grid_backward_range = grid_backward_range
        self.grid_side_range = grid_side_range
        
        # Initialize state variables
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.current_v = 0.0
        self.current_steering = 0.0
        self.global_path = None
        self.closest_wp_idx = 0
        self.obstacles = None
        self.obstacle_grid = None
        
    def motion(self, x, u, dt):
        """
        Vehicle motion model simulation (bicycle model)
        x: [x(m), y(m), yaw(rad), v(m/s)]
        u: [a(m/s²), delta(rad)]
        """
        # Make a copy to avoid modifying the original array
        x_new = x.copy()
        
        # Bicycle model equations
        x_new[0] += x_new[3] * np.cos(x_new[2]) * dt
        x_new[1] += x_new[3] * np.sin(x_new[2]) * dt
        x_new[2] += x_new[3] * np.tan(u[1]) / self.wheelbase * dt
        x_new[3] += u[0] * dt
        
        # Speed limit
        x_new[3] = max(min(x_new[3], self.max_speed_ms), self.min_speed_ms)
        
        # Normalize yaw angle
        x_new[2] = self.normalize_angle(x_new[2])
        return x_new
    
    def calc_dynamic_window(self, x, v_current, delta_current):
        """
        Calculate possible speed and steering angle range considering dynamic constraints and current state
        Returns [v_lower, v_upper, delta_lower, delta_upper]
        """
        # Speed range
        v_min = self.min_speed_ms
        v_max = self.max_speed_ms
        v_delta = self.max_accel_ms * self.predict_time
        v_lower = max(v_min, v_current - v_delta)
        v_upper = min(v_max, v_current + v_delta)
        
        # Steering angle limit
        delta_min = self.min_steering_rad
        delta_max = self.max_steering_rad
        
        # Steering rate limit
        d_delta = self.max_steering_rate_rad * self.predict_time
        delta_lower = max(delta_min, delta_current - d_delta)
        delta_upper = min(delta_max, delta_current + d_delta)
        
        return [v_lower, v_upper, delta_lower, delta_upper]
    
    def calc_to_goal_cost(self, trajectory, goal):
        """
        Calculate heading cost based on the trajectory's heading relative to the goal
        Returns a cost value normalized to 0-1 range
        """
        traj_heading = trajectory[-1, 2]
        goal_heading = np.arctan2(goal[1] - trajectory[-1, 1], goal[0] - trajectory[-1, 0])
        angle_diff = abs(self.normalize_angle(traj_heading - goal_heading))
        
        # Normalize to 0~1 range
        return angle_diff / np.pi
    
    def calc_obstacle_cost(self, trajectory, obstacles):
        """
        Calculate obstacle cost based on distance to obstacles
        Returns a cost value (infinite if collision detected)
        """
        if obstacles is None or len(obstacles) == 0:
            return 0.0
        
        # Check for collision
        if self.check_collision(trajectory, obstacles):
            return float('inf')
        
        # Calculate cost based on minimum distance to obstacles
        SAFETY_RADIUS = 1.0  # Safety radius (m) - reduced from original for simpler calculation
        VEHICLE_WIDTH = 0.3  # Vehicle width (m) - F1TENTH car is narrower than regular car
        
        # Use KD-tree for efficient nearest neighbor search
        obstacles_array = np.array(obstacles)
        obstacle_tree = cKDTree(obstacles_array)
        traj_points = trajectory[:, 0:2]
        
        # Just check a subset of points for performance
        check_idx = np.linspace(0, len(traj_points)-1, min(5, len(traj_points)), dtype=int)
        distances, _ = obstacle_tree.query(traj_points[check_idx], k=1)
        min_dist = np.min(distances)
        
        if min_dist < SAFETY_RADIUS + VEHICLE_WIDTH/2:
            return np.exp(SAFETY_RADIUS - min_dist)
        return 0.0
    
    def calc_speed_cost(self, v):
        """
        Calculate speed cost - lower when speed is closer to maximum speed
        Returns a cost value normalized to 0-1 range
        """
        return 1.0 - (v / self.max_speed_ms)
    
    def calc_trajectory(self, x_init, v, delta, predict_time):
        """
        Predict trajectory with given speed and steering angle
        Returns a 2D array where each row is [x, y, yaw, v]
        """
        x = np.array(x_init).copy()
        trajectory = np.array([x])
        time = 0.0
        u = np.array([0.0, delta])
        
        # Simplified trajectory calculation - fewer points for performance
        steps = max(3, int(predict_time / self.dt))
        step_size = predict_time / steps
        
        for i in range(steps):
            # Assign v to x[3] only at first step
            if i == 0:
                x[3] = v
                
            x = self.motion(x, u, step_size)
            trajectory = np.vstack((trajectory, x.copy()))
        
        return trajectory
    
    def calc_control_and_trajectory_with_candidates(self, x, dw, target_idx, obstacles):
        """
        Calculate optimal control input and trajectory + return all candidate trajectories
        Returns (best_u, best_trajectory, all_trajectories, cost_components)
        """
        start_time = time.time()  # For timeout detection
        
        x_init = np.array(x).copy()
        min_cost = float('inf')
        best_u = [0.0, 0.0]
        cost_components = [0.0, 0.0, 0.0]  # [to_goal, speed, obstacle]
        best_trajectory = np.array([x_init])
        all_trajectories = []
        
        # Dynamic window
        v_min = dw[0]
        v_max = dw[1]
        delta_min = dw[2]
        delta_max = dw[3]
        
        # Speed sampling
        v_samples = np.linspace(v_min, v_max, self.num_speed_sample)
        
        # Steering angle sampling
        delta_samples = np.linspace(delta_min, delta_max, self.num_steering_sample)
        
        # Calculate trajectories
        for v in v_samples:
            for delta in delta_samples:
                # Check timeout - limit to 0.5 seconds
                if time.time() - start_time > 0.5:
                    print("Warning: Trajectory calculation timeout, returning best so far")
                    break
                    
                # Calculate trajectory
                trajectory = self.calc_trajectory(x_init, v, delta, self.predict_time)
                
                # Save candidate trajectory
                all_trajectories.append(trajectory)
                
                # Heading to goal cost
                to_goal_cost = self.calc_to_goal_cost(trajectory, self.global_path[target_idx])
                
                # Speed cost
                speed_cost = self.calc_speed_cost(v)
                
                # Obstacle cost (simplified)
                ob_cost = self.calc_obstacle_cost(trajectory, obstacles)
                
                # Total cost calculation
                final_cost = (self.weight_to_goal * to_goal_cost + 
                            self.weight_speed * speed_cost + 
                            self.weight_obstacle * ob_cost)
                
                # Skip invalid trajectories
                if np.isnan(final_cost) or np.isinf(final_cost):
                    continue
                
                # Update best trajectory
                if min_cost > final_cost:
                    min_cost = final_cost
                    best_u = [v, delta]
                    best_trajectory = trajectory
                    cost_components = [self.weight_to_goal * to_goal_cost, 
                                    self.weight_speed * speed_cost, 
                                    self.weight_obstacle * ob_cost]
            
            # Check timeout between speed iterations
            if time.time() - start_time > 0.5:
                break
        
        # If no valid path, use safe default value
        if min_cost == float('inf'):
            best_u = [max(self.min_speed_ms, self.current_v * 0.8), self.current_steering]
            best_trajectory = self.calc_trajectory(x_init, best_u[0], best_u[1], self.predict_time)
            cost_components = [float('inf'), 0, 0]
        
        return best_u, best_trajectory, all_trajectories, cost_components
    
    def normalize_angle(self, angle):
        """Normalize angle to [-pi, pi]"""
        while angle > np.pi:
            angle -= 2.0 * np.pi
        while angle < -np.pi:
            angle += 2.0 * np.pi
        return angle
    
    def update(self, current_pose, current_yaw, current_v, current_steering, 
              global_path, closest_wp_idx, obstacles, obstacle_grid=None):
        """Update controller state with current vehicle and environment information"""
        self.current_x = current_pose[0]
        self.current_y = current_pose[1]
        self.current_yaw = self.normalize_angle(current_yaw)
        self.current_v = current_v
        self.current_steering = self.normalize_angle(current_steering)
        self.global_path = global_path
        self.closest_wp_idx = closest_wp_idx
        self.obstacles = obstacles
        self.obstacle_grid = obstacle_grid
    
    def run_step_with_trajectories(self):
        """
        Run one step of DWA control algorithm and return control command and trajectories
        Returns (v_target, delta, best_trajectory, all_trajectories, cost)
        """
        # Start timeout timer
        start_time = time.time()
        
        if self.global_path is None or self.closest_wp_idx is None:
            return 0.0, 0.0, None, [], [float('inf'), 0, 0, 0]  # If no path, return stop + empty trajectory
        
        x = np.array([self.current_x, self.current_y, self.current_yaw, self.current_v])
        
        # Set target point
        target_idx = min(self.closest_wp_idx + self.look_ahead_point, len(self.global_path) - 1)
        
        # Calculate dynamic window based on current state
        dw = self.calc_dynamic_window(x, self.current_v, self.current_steering)
        
        # Check if we have time to run full calculation
        if time.time() - start_time > 0.3:  # If already spent 0.3s, return defaults
            print("Warning: DWA timeout before calculation")
            return self.current_v, self.current_steering, None, [], [0, 0, 0]
        
        # Calculate optimal control input and trajectory
        u, best_trajectory, all_trajectories, cost = self.calc_control_and_trajectory_with_candidates(
            x=x,
            dw=dw,
            target_idx=target_idx,
            obstacles=self.obstacles
        )
        
        # Extract target speed and steering angle
        v_target = u[0]  # Target speed 
        delta = u[1]     # Target steering angle (rad)
        
        # Safety limit
        v_target = max(min(v_target, self.max_speed_ms), self.min_speed_ms)
        delta = max(min(delta, self.max_steering_rad), self.min_steering_rad)
        delta = self.normalize_angle(delta)
        
        return v_target, delta, best_trajectory, all_trajectories, cost
    
    def local_to_global(self, points_local):
        """Convert local coordinates to global coordinates"""
        if not isinstance(points_local, np.ndarray):
            points_local = np.array(points_local)
        
        cos_yaw = np.cos(self.current_yaw)
        sin_yaw = np.sin(self.current_yaw)
        
        points_global = np.zeros_like(points_local)
        points_global[:, 0] = points_local[:, 0] * cos_yaw - points_local[:, 1] * sin_yaw + self.current_x
        points_global[:, 1] = points_local[:, 0] * sin_yaw + points_local[:, 1] * cos_yaw + self.current_y
        
        return points_global
    
    def global_to_local(self, points_global):
        """Convert global coordinates to local coordinates"""
        if not isinstance(points_global, np.ndarray):
            points_global = np.array(points_global)
        
        dx = points_global[:, 0] - self.current_x
        dy = points_global[:, 1] - self.current_y
        
        cos_yaw = np.cos(-self.current_yaw)
        sin_yaw = np.sin(-self.current_yaw)
        
        points_local = np.zeros_like(points_global)
        points_local[:, 0] = dx * cos_yaw - dy * sin_yaw
        points_local[:, 1] = dx * sin_yaw + dy * cos_yaw
        
        return points_local
    
    def check_collision(self, trajectory, obstacles):
        """Check if trajectory collides with obstacles (simplified version)"""
        if obstacles is None or len(obstacles) == 0:
            return False
        
        # For F1TENTH car, simplified collision check using circle approximation
        SAFETY_DIST = 0.15  # Safety distance around vehicle (m) - reduced from original
        VEHICLE_RADIUS = 0.15  # Approximate vehicle radius (m)
        threshold = SAFETY_DIST + VEHICLE_RADIUS
        
        # For optimization, build KD-tree once
        obstacle_tree = cKDTree(obstacles)
        
        # Check only a few points along trajectory for efficiency
        check_points = np.linspace(0, len(trajectory)-1, min(3, len(trajectory)), dtype=int)
        
        for i in check_points:
            position = trajectory[i, 0:2]
            
            # Query the closest obstacle
            distance, _ = obstacle_tree.query(position, k=1)
            
            # Check if distance is less than threshold
            if distance < threshold:
                return True
                
        return False 