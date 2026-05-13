#!/usr/bin/env python3

"""
DWA Controller Implementation for F1TENTH
This module provides a Dynamic Window Approach controller
that uses the Cython-optimized core for performance-critical functions.
"""

import numpy as np
from scipy.spatial import cKDTree
import os
import time

# Import Cython optimized core
try:
    from f1tenth_dwa_package.controller.algorithm import dwa_core_cy as dwa_core
except ImportError:
    print("Warning: Could not import Cython module. Using Python fallback.")
    # This fallback should only be used for development/debugging
    from f1tenth_dwa_package.controller.algorithm import dwa_core_py as dwa_core


class DWAController:
    """
    DWA Controller for F1TENTH
    Implements the Dynamic Window Approach for local obstacle avoidance
    with path tracking.
    """
    
    def __init__(self, config=None):
        """
        Initialize the DWA controller with configuration parameters
        
        Args:
            config: Dictionary containing configuration parameters
        """
        # Default parameters
        self.look_ahead_point = 5
        self.max_speed_ms = 3.0
        self.min_speed_ms = 0.5
        self.max_accel_ms = 1.5
        self.max_steering_rad = 0.4189
        self.min_steering_rad = -0.4189
        self.max_steering_rate_rad = 1.0
        self.wheelbase = 0.3302
        self.num_speed_sample = 5
        self.num_steering_sample = 9
        self.predict_time = 1.5
        self.dt = 0.1
        self.weight_to_goal = 0.7
        self.weight_speed = 0.2
        self.weight_obstacle = 1.0
        self.steer_window_rad = 0.3
        self.velocity_window_ms = 1.0
        self.grid_size = 0.05
        self.grid_forward_range = 5.0
        self.grid_backward_range = 1.0
        self.grid_side_range = 2.0
        self.vehicle_width = 0.2032
        self.vehicle_length = 0.3302
        self.safety_radius = 0.3
        
        # State variables
        self.current_x = None
        self.current_y = None
        self.current_yaw = None
        self.current_v = None
        self.current_steering = None
        self.global_path = None
        self.closest_wp_idx = None
        self.obstacles = None
        self.obstacle_grid = None
        
        # Override defaults with provided config
        if config:
            for key, value in config.items():
                if hasattr(self, key):
                    setattr(self, key, value)
    
    def update(self, current_pose, current_yaw, current_v, current_steering, 
               global_path, closest_wp_idx, obstacles):
        """
        Update the controller state with current information
        
        Args:
            current_pose: Current pose [x, y]
            current_yaw: Current yaw angle (rad)
            current_v: Current velocity (m/s)
            current_steering: Current steering angle (rad)
            global_path: Global path as array of [x, y] points
            closest_wp_idx: Index of closest waypoint in global path
            obstacles: List of obstacle positions as array of [x, y] points
        """
        self.current_x = current_pose[0]
        self.current_y = current_pose[1]
        self.current_yaw = current_yaw
        self.current_v = current_v
        self.current_steering = current_steering
        self.global_path = global_path
        self.closest_wp_idx = closest_wp_idx
        self.obstacles = obstacles
        self.obstacle_grid = None  # Reset obstacle grid
        
    def run_step(self):
        """
        Run one step of the DWA controller
        
        Returns:
            Tuple of (best_u, best_trajectory, all_trajectories)
            - best_u: Best control input [acceleration, steering]
            - best_trajectory: Best trajectory as array of [x, y, yaw, v]
            - all_trajectories: All candidate trajectories for visualization
        """
        # Check if controller is properly initialized
        if (self.current_x is None or self.current_y is None or
            self.current_yaw is None or self.current_v is None or
            self.current_steering is None or self.global_path is None or
            self.closest_wp_idx is None):
            return [0.0, 0.0], np.array([[self.current_x, self.current_y, self.current_yaw, self.current_v]]), []
        
        # Calculate lookahead target point
        target_idx = min(self.closest_wp_idx + self.look_ahead_point, len(self.global_path) - 1)
        target = self.global_path[target_idx]
        
        # Current state
        x = np.array([self.current_x, self.current_y, self.current_yaw, self.current_v])
        obstacles_array = np.array(self.obstacles) if self.obstacles is not None and len(self.obstacles) > 0 else np.empty((0, 2))
        
        # Calculate dynamic window
        dw = dwa_core.calc_dynamic_window(
            x, 
            self.current_v, 
            self.current_steering,
            self.min_speed_ms,
            self.max_speed_ms,
            self.min_steering_rad,
            self.max_steering_rad,
            self.max_accel_ms,
            self.max_steering_rate_rad,
            self.predict_time
        )
        
        # Find best trajectory using DWA
        start_time = time.time()
        best_u, best_trajectory, all_trajectories = self._calc_control_and_trajectory(
            x, dw, target, obstacles_array
        )
        end_time = time.time()
        
        # Debug time
        # print(f"DWA calculation time: {end_time - start_time:.5f} seconds")
        
        return best_u, best_trajectory, all_trajectories
    
    def _calc_control_and_trajectory(self, x, dw, target, obstacles):
        """
        Calculate optimal control input and trajectory
        
        Args:
            x: Current state [x, y, yaw, v]
            dw: Dynamic window [v_min, v_max, delta_min, delta_max]
            target: Target point [x, y]
            obstacles: Obstacle positions as array of [x, y]
            
        Returns:
            Tuple of (best_u, best_trajectory, all_trajectories)
        """
        x_init = x.copy()
        min_cost = float('inf')
        best_u = [0.0, 0.0]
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
        
        # Generate and evaluate all trajectories
        for v in v_samples:
            for delta in delta_samples:
                # Calculate trajectory
                trajectory = dwa_core.calc_trajectory(
                    x_init, 
                    v, 
                    delta, 
                    self.predict_time,
                    self.dt,
                    self.wheelbase,
                    self.max_speed_ms,
                    self.min_speed_ms
                )
                
                # Calculate costs
                to_goal_cost = dwa_core.calc_to_goal_cost(trajectory, target)
                speed_cost = dwa_core.calc_speed_cost(v, self.max_speed_ms)
                obstacle_cost = dwa_core.calc_obstacle_cost(trajectory, obstacles, self.safety_radius)
                
                # Calculate final cost
                final_cost = (
                    self.weight_to_goal * to_goal_cost +
                    self.weight_speed * speed_cost +
                    self.weight_obstacle * obstacle_cost
                )
                
                # Save all trajectories for visualization
                all_trajectories.append((trajectory, final_cost))
                
                # Update best trajectory
                if final_cost < min_cost:
                    min_cost = final_cost
                    best_u = [0.0, delta]  # We use constant velocity model in trajectory calc
                    best_trajectory = trajectory
        
        return best_u, best_trajectory, all_trajectories
    
    def load_global_path(self, filepath):
        """
        Load global path from a numpy file
        
        Args:
            filepath: Path to the numpy file containing global path
            
        Returns:
            Global path as array of [x, y] points
        """
        if not os.path.exists(filepath):
            raise FileNotFoundError(f"Global path file not found: {filepath}")
        
        try:
            global_path = np.load(filepath)
            return global_path
        except Exception as e:
            raise Exception(f"Failed to load global path: {e}")
    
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
