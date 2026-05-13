"""
Pure Python implementation of DWA algorithm for F1TENTH
This file will be used if Cython implementation fails to load
"""

import numpy as np
import math

def dwa_control(x, y, yaw, v, w, global_path, goal_x, goal_y, 
              laser_ranges, laser_angles, min_range):
    """
    DWA (Dynamic Window Approach) control algorithm
    Returns optimal velocity and angular velocity.
    
    Args:
        x, y, yaw: Current position and orientation
        v, w: Current linear and angular velocity
        global_path: Global path (N x 2 array)
        goal_x, goal_y: Current goal point
        laser_ranges: Lidar distance values
        laser_angles: Lidar angle values
        min_range: Minimum obstacle distance
        
    Returns:
        (best_v, best_w): Optimal velocity and angular velocity
    """
    # Constants
    MAX_SPEED = 5.0  # maximum speed [m/s]
    MIN_SPEED = 0.0  # minimum speed [m/s]
    MAX_ACCEL = 5.0  # maximum acceleration [m/s²]
    MAX_DYAW_RATE = 2.0  # maximum angular velocity [rad/s]
    HEADING_COST_GAIN = 0.8  # heading cost weight
    VELOCITY_COST_GAIN = 0.3  # velocity cost weight
    OBSTACLE_COST_GAIN = 1.5  # obstacle cost weight
    PATH_COST_GAIN = 0.8  # path cost weight
    DT = 0.1  # time step [s]
    PREDICT_TIME = 2.0  # prediction horizon [s]
    
    # Calculate dynamic window
    vs_min = max(MIN_SPEED, v - MAX_ACCEL * DT)
    vs_max = min(MAX_SPEED, v + MAX_ACCEL * DT)
    ws_min = max(-MAX_DYAW_RATE, w - MAX_DYAW_RATE * DT)
    ws_max = min(MAX_DYAW_RATE, w + MAX_DYAW_RATE * DT)
    
    # Sampling resolution
    v_resolution = 0.1
    w_resolution = 0.1
    
    # Number of simulation steps
    n_steps = int(PREDICT_TIME / DT)
    
    # Convert all inputs to numpy arrays with correct dtype
    x = float(x)
    y = float(y)
    yaw = float(yaw)
    v = float(v)
    w = float(w)
    goal_x = float(goal_x)
    goal_y = float(goal_y)
    min_range = float(min_range)
    
    # Ensure arrays are contiguous float64
    if not isinstance(global_path, np.ndarray):
        global_path = np.array(global_path, dtype=np.float64)
    if not isinstance(laser_ranges, np.ndarray):
        laser_ranges = np.array(laser_ranges, dtype=np.float64)
    if not isinstance(laser_angles, np.ndarray):
        laser_angles = np.array(laser_angles, dtype=np.float64)
    
    global_path_len = global_path.shape[0]
    laser_len = laser_ranges.shape[0]
    
    # Initialize best trajectory
    min_cost = float('inf')
    best_v = 0.0
    best_w = 0.0
    
    # Sample from dynamic window
    v_tmp = vs_min
    while v_tmp <= vs_max:
        w_tmp = ws_min
        while w_tmp <= ws_max:
            # Initialize trajectory
            x_pred = x
            y_pred = y
            yaw_pred = yaw
            obstacle_cost = 0.0
            collision = False
            
            # Simulate trajectory
            for step in range(n_steps):
                # Motion model
                x_pred = x_pred + v_tmp * math.cos(yaw_pred) * DT
                y_pred = y_pred + v_tmp * math.sin(yaw_pred) * DT
                yaw_pred = yaw_pred + w_tmp * DT
                
                # Obstacle check
                min_dist = 100.0
                for i in range(laser_len):
                    angle = laser_angles[i] + yaw
                    r_x = x_pred + laser_ranges[i] * math.cos(angle)
                    r_y = y_pred + laser_ranges[i] * math.sin(angle)
                    dist = math.sqrt((r_x - x_pred)**2 + (r_y - y_pred)**2)
                    
                    if dist < min_dist:
                        min_dist = dist
                
                # Calculate collision cost
                if min_dist < 0.2:  # Collision threshold
                    collision = True
                    break
                elif min_dist < 1.0:
                    obstacle_cost += 1.0 / min_dist
            
            # Skip if collision detected
            if collision:
                w_tmp += w_resolution
                continue
            
            # Calculate heading cost (angle difference to goal)
            goal_angle = math.atan2(goal_y - y_pred, goal_x - x_pred)
            heading_cost = abs(goal_angle - yaw_pred)
            if heading_cost > math.pi:
                heading_cost = 2 * math.pi - heading_cost
            
            # Calculate velocity cost (prefer higher velocities)
            velocity_cost = MAX_SPEED - v_tmp
            
            # Calculate path cost (minimum distance to global path)
            min_path_dist = float('inf')
            for i in range(global_path_len):
                dx = global_path[i, 0] - x_pred
                dy = global_path[i, 1] - y_pred
                dist = math.sqrt(dx*dx + dy*dy)
                if dist < min_path_dist:
                    min_path_dist = dist
            path_cost = min_path_dist
            
            # Calculate final cost
            final_cost = (HEADING_COST_GAIN * heading_cost +
                        VELOCITY_COST_GAIN * velocity_cost +
                        OBSTACLE_COST_GAIN * obstacle_cost / n_steps +
                        PATH_COST_GAIN * path_cost)
            
            # Update optimal trajectory
            if final_cost < min_cost:
                min_cost = final_cost
                best_v = v_tmp
                best_w = w_tmp
            
            w_tmp += w_resolution
        v_tmp += v_resolution
    
    return float(best_v), float(best_w)