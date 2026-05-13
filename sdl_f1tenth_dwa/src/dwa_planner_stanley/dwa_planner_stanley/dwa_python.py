#!/usr/bin/env python3

import numpy as np
import math
from scipy.spatial import cKDTree

class DWACore:
    """
    Pure Python implementation of Dynamic Window Approach algorithm
    This is used as a fallback if Cython version fails to compile
    """
    def __init__(self, 
                 wheelbase,
                 max_speed_ms,
                 min_speed_ms,
                 max_accel_ms,
                 max_steering_rad,
                 min_steering_rad,
                 max_steering_rate_rad,
                 num_speed_sample,
                 num_steering_sample,
                 predict_time,
                 dt,
                 weight_to_goal,
                 weight_speed,
                 weight_obstacle,
                 steer_window_rad,
                 velocity_window_ms,
                 grid_size,
                 grid_forward_range,
                 grid_backward_range,
                 grid_side_range,
                 vehicle_width,
                 vehicle_length,
                 obstacle_safety_distance):
        """
        Initialize DWA controller
        
        Args:
            wheelbase (float): Vehicle wheelbase [m]
            max_speed_ms (float): Maximum speed [m/s]
            min_speed_ms (float): Minimum speed [m/s]
            max_accel_ms (float): Maximum acceleration [m/s^2]
            max_steering_rad (float): Maximum steering angle [rad]
            min_steering_rad (float): Minimum steering angle [rad]
            max_steering_rate_rad (float): Maximum steering rate [rad/s]
            num_speed_sample (int): Number of speed samples
            num_steering_sample (int): Number of steering samples
            predict_time (float): Prediction time [s]
            dt (float): Time step [s]
            weight_to_goal (float): Weight for goal cost
            weight_speed (float): Weight for speed cost
            weight_obstacle (float): Weight for obstacle cost
            steer_window_rad (float): Steering window for dynamic window [rad]
            velocity_window_ms (float): Velocity window for dynamic window [m/s]
            grid_size (float): Grid size for obstacle map [m]
            grid_forward_range (float): Grid forward range [m]
            grid_backward_range (float): Grid backward range [m]
            grid_side_range (float): Grid side range [m]
            vehicle_width (float): Vehicle width [m]
            vehicle_length (float): Vehicle length [m]
            obstacle_safety_distance (float): Safety distance to obstacles [m]
        """
        self.wheelbase = wheelbase
        self.max_speed_ms = max_speed_ms
        self.min_speed_ms = min_speed_ms
        self.max_accel_ms = max_accel_ms
        self.max_steering_rad = max_steering_rad
        self.min_steering_rad = min_steering_rad
        self.max_steering_rate_rad = max_steering_rate_rad
        self.num_speed_sample = num_speed_sample
        self.num_steering_sample = num_steering_sample
        self.predict_time = predict_time
        self.dt = dt
        self.weight_to_goal = weight_to_goal
        self.weight_speed = weight_speed
        self.weight_obstacle = weight_obstacle
        self.steer_window_rad = steer_window_rad
        self.velocity_window_ms = velocity_window_ms
        self.grid_size = grid_size
        self.grid_forward_range = grid_forward_range
        self.grid_backward_range = grid_backward_range
        self.grid_side_range = grid_side_range
        self.vehicle_width = vehicle_width
        self.vehicle_length = vehicle_length
        self.obstacle_safety_distance = obstacle_safety_distance
    
    def normalize_angle(self, angle):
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
    
    def motion(self, x, v, delta, dt):
        """
        Bicycle model motion equations
        
        Args:
            x (list): State [x, y, yaw, v, delta]
            v (float): Target velocity [m/s]
            delta (float): Steering angle [rad]
            dt (float): Time step [s]
        
        Returns:
            np.ndarray: Next state
        """
        next_x = x.copy()
        
        # Update state
        next_x[0] += x[3] * np.cos(x[2]) * dt
        next_x[1] += x[3] * np.sin(x[2]) * dt
        next_x[2] += x[3] * np.tan(delta) / self.wheelbase * dt
        next_x[3] = v  # Set velocity directly
        next_x[4] = delta  # Set steering directly
        
        # Normalize angle
        next_x[2] = self.normalize_angle(next_x[2])
        
        return next_x
    
    def calc_trajectory(self, x_init, v, delta):
        """
        Calculate trajectory given initial state and controls
        
        Args:
            x_init (np.ndarray): Initial state [x, y, yaw, v, delta]
            v (float): Target velocity [m/s]
            delta (float): Steering angle [rad]
        
        Returns:
            np.ndarray: Trajectory as 2D array with shape (N, 5) [x, y, yaw, v, delta]
        """
        x = x_init.copy()
        time = 0.0
        steps = int(self.predict_time / self.dt) + 1
        trajectory = np.zeros((steps, 5))
        
        # First point
        trajectory[0] = x
        
        # Simulate motion
        i = 1
        while time < self.predict_time:
            x = self.motion(x, v, delta, self.dt)
            trajectory[i] = x
            time += self.dt
            i += 1
            if i >= steps:
                break
        
        return trajectory[:i]
    
    def calc_to_goal_cost(self, trajectory, goal):
        """
        Calculate heading cost
        
        Args:
            trajectory (np.ndarray): Trajectory
            goal (np.ndarray): Goal point [x, y]
        
        Returns:
            float: Heading cost
        """
        # Get heading at the end of trajectory
        traj_heading = trajectory[-1, 2]
        
        # Calculate heading to goal
        goal_heading = np.arctan2(
            goal[1] - trajectory[-1, 1],
            goal[0] - trajectory[-1, 0]
        )
        
        # Calculate angle difference
        angle_diff = abs(self.normalize_angle(traj_heading - goal_heading))
        
        # Normalize to 0~1 range
        return angle_diff / np.pi
    
    def calc_speed_cost(self, v):
        """
        Calculate speed cost
        
        Args:
            v (float): Velocity [m/s]
        
        Returns:
            float: Speed cost
        """
        # Lower cost for higher speed
        return 1.0 - (v / self.max_speed_ms)
    
    def calc_obstacle_cost(self, trajectory, obstacles):
        """
        Calculate obstacle cost
        
        Args:
            trajectory (np.ndarray): Trajectory
            obstacles (np.ndarray): Obstacles
        
        Returns:
            float: Obstacle cost
        """
        # If no obstacles, return zero cost
        if obstacles.size == 0:
            return 0.0
        
        # Calculate safety radius
        safety_radius = self.obstacle_safety_distance + self.vehicle_width / 2.0
        
        # Check each trajectory point against obstacles
        min_dist = float('inf')
        
        for i in range(len(trajectory)):
            for j in range(len(obstacles)):
                dx = trajectory[i, 0] - obstacles[j, 0]
                dy = trajectory[i, 1] - obstacles[j, 1]
                dist = np.sqrt(dx*dx + dy*dy)
                
                if dist < min_dist:
                    min_dist = dist
        
        # If collision detected
        if min_dist <= safety_radius:
            return float('inf')
        
        # Exponential cost based on distance
        if min_dist < safety_radius * 2.0:
            return np.exp(safety_radius * 2.0 - min_dist)
        
        return 0.0
    
    def calc_control_and_trajectory(self, x_init, current_v, current_delta, goal_point, obstacles):
        """
        Calculate optimal control input and trajectory
        
        Args:
            x_init (np.ndarray): Initial state [x, y, yaw]
            current_v (float): Current velocity [m/s]
            current_delta (float): Current steering angle [rad]
            goal_point (np.ndarray): Goal point [x, y]
            obstacles (np.ndarray): Obstacles
        
        Returns:
            tuple: (best_v, best_delta, best_trajectory, all_trajectories)
        """
        # Initialize state
        x = np.zeros(5)
        x[0] = x_init[0]  # x
        x[1] = x_init[1]  # y
        x[2] = x_init[2]  # yaw
        x[3] = current_v  # v
        x[4] = current_delta  # delta
        
        # Goal point
        goal = goal_point.copy()
        
        # Calculate dynamic window
        v_delta = self.max_accel_ms * self.dt
        v_min = max(self.min_speed_ms, current_v - v_delta)
        v_max = min(self.max_speed_ms, current_v + v_delta)
        
        delta_delta = self.max_steering_rate_rad * self.dt
        delta_min = max(self.min_steering_rad, current_delta - delta_delta)
        delta_max = min(self.max_steering_rad, current_delta + delta_delta)
        
        # Velocity sampling
        v_step = (v_max - v_min) / max(1, self.num_speed_sample - 1)
        
        # Steering sampling
        delta_step = (delta_max - delta_min) / max(1, self.num_steering_sample - 1)
        
        # Initialize best values
        min_cost = float('inf')
        best_v = 0.0
        best_delta = 0.0
        best_trajectory = None
        all_trajectories = []
        
        # Convert obstacles to ndarray if not already
        if isinstance(obstacles, list):
            obstacles = np.array(obstacles)
        
        # Evaluate all control inputs in dynamic window
        for i in range(self.num_speed_sample):
            v = v_min + i * v_step
            
            for j in range(self.num_steering_sample):
                delta = delta_min + j * delta_step
                
                # Calculate trajectory
                trajectory = self.calc_trajectory(x, v, delta)
                
                # Save trajectory for visualization
                all_trajectories.append(trajectory)
                
                # Skip if trajectory is empty
                if len(trajectory) <= 1:
                    continue
                
                # Calculate costs
                to_goal_cost = self.calc_to_goal_cost(trajectory, goal)
                speed_cost = self.calc_speed_cost(v)
                obstacle_cost = self.calc_obstacle_cost(trajectory, obstacles)
                
                # Skip if collision detected
                if obstacle_cost == float('inf'):
                    continue
                
                # Calculate total cost
                total_cost = (self.weight_to_goal * to_goal_cost + 
                              self.weight_speed * speed_cost + 
                              self.weight_obstacle * obstacle_cost)
                
                # Update best cost
                if total_cost < min_cost:
                    min_cost = total_cost
                    best_v = v
                    best_delta = delta
                    best_trajectory = trajectory
        
        # If no valid trajectory found, use zero controls
        if min_cost == float('inf'):
            best_v = 0.0
            best_delta = 0.0
            best_trajectory = self.calc_trajectory(x, best_v, best_delta)
        
        return best_v, best_delta, best_trajectory, all_trajectories 