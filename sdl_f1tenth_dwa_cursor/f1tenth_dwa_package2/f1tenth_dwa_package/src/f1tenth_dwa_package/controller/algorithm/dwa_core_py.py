#!/usr/bin/env python3

"""
Pure Python implementation of DWA core functions.
This serves as a fallback when the Cython implementation cannot be loaded.
"""

import numpy as np
from scipy.spatial import cKDTree

def normalize_angle(angle):
    """Normalize angle to [-pi, pi]"""
    normalized_angle = angle
    while normalized_angle > np.pi:
        normalized_angle -= 2.0 * np.pi
    while normalized_angle < -np.pi:
        normalized_angle += 2.0 * np.pi
    return normalized_angle

def motion(x, u, dt, wheelbase, max_speed, min_speed):
    """
    Bicycle model motion simulation
    x: [x(m), y(m), yaw(rad), v(m/s)]
    u: [a(m/s²), delta(rad)]
    """
    x_new = np.zeros(4)
    
    # Copy input state
    x_new[0] = x[0]  # x
    x_new[1] = x[1]  # y
    x_new[2] = x[2]  # yaw
    x_new[3] = x[3]  # v
    
    # Bicycle model equation
    x_new[0] += x_new[3] * np.cos(x_new[2]) * dt
    x_new[1] += x_new[3] * np.sin(x_new[2]) * dt
    x_new[2] += x_new[3] * np.tan(u[1]) / wheelbase * dt
    x_new[3] += u[0] * dt
    
    # Speed limit
    if x_new[3] > max_speed:
        x_new[3] = max_speed
    elif x_new[3] < min_speed:
        x_new[3] = min_speed
    
    # Normalize yaw angle
    x_new[2] = normalize_angle(x_new[2])
    
    return x_new

def calc_dynamic_window(x, v_current, delta_current,
                       min_speed, max_speed, min_steering, max_steering,
                       max_accel, max_steering_rate, predict_time):
    """
    Calculate dynamic window
    Returns: [v_min, v_max, delta_min, delta_max]
    """
    dw = np.zeros(4)
    
    # Speed range
    v_min = min_speed
    v_max = max_speed
    v_delta = max_accel * predict_time
    
    # Dynamic constraints on velocity
    dw[0] = max(v_min, v_current - v_delta)  # v_lower
    dw[1] = min(v_max, v_current + v_delta)  # v_upper
    
    # Steering angle limit
    delta_min = min_steering
    delta_max = max_steering
    
    # Steering rate limit
    d_delta = max_steering_rate * predict_time
    
    # Dynamic constraints on steering
    dw[2] = max(delta_min, delta_current - d_delta)  # delta_lower
    dw[3] = min(delta_max, delta_current + d_delta)  # delta_upper
    
    return dw

def calc_trajectory(x_init, v, delta, predict_time, dt, wheelbase, max_speed, min_speed):
    """
    Predict trajectory with given speed and steering angle
    Returns: trajectory array of shape (n_steps, 4) where each row is [x, y, yaw, v]
    """
    n_steps = int(predict_time / dt) + 1
    trajectory = np.zeros((n_steps, 4))
    
    # Initial state
    x = x_init.copy()
    u = np.array([0.0, delta])
    
    # Set initial velocity at first step
    x[3] = v
    
    # First point in trajectory is initial state
    trajectory[0, :] = x
    
    # Generate trajectory
    for i in range(1, n_steps):
        x = motion(x, u, dt, wheelbase, max_speed, min_speed)
        trajectory[i, :] = x
    
    return trajectory

def calc_to_goal_cost(trajectory, goal):
    """
    Calculate heading cost to goal
    Returns: normalized cost (0-1)
    """
    traj_heading = trajectory[-1, 2]
    goal_heading = np.arctan2(goal[1] - trajectory[-1, 1],
                              goal[0] - trajectory[-1, 0])
    
    angle_diff = abs(normalize_angle(traj_heading - goal_heading))
    
    # Normalize to 0-1 range
    return angle_diff / np.pi

def calc_speed_cost(v, max_speed):
    """
    Calculate speed cost (lower is better)
    Returns: normalized cost (0-1)
    """
    return 1.0 - (v / max_speed)

def get_vehicle_corners(x, y, yaw, length, width):
    """
    Get the four corners of the vehicle
    Returns: corners array of shape (4, 2)
    """
    corners = np.zeros((4, 2))
    
    cos_yaw = np.cos(yaw)
    sin_yaw = np.sin(yaw)
    half_length = length / 2.0
    half_width = width / 2.0
    
    # Front right
    corners[0, 0] = x + half_length * cos_yaw - half_width * sin_yaw
    corners[0, 1] = y + half_length * sin_yaw + half_width * cos_yaw
    
    # Front left
    corners[1, 0] = x + half_length * cos_yaw + half_width * sin_yaw
    corners[1, 1] = y + half_length * sin_yaw - half_width * cos_yaw
    
    # Rear left
    corners[2, 0] = x - half_length * cos_yaw + half_width * sin_yaw
    corners[2, 1] = y - half_length * sin_yaw - half_width * cos_yaw
    
    # Rear right
    corners[3, 0] = x - half_length * cos_yaw - half_width * sin_yaw
    corners[3, 1] = y - half_length * sin_yaw + half_width * cos_yaw
    
    return corners

def is_point_too_close(corners, obs_x, obs_y, threshold):
    """
    Check if obstacle point is too close to any vehicle corner
    """
    for i in range(4):
        dist = np.sqrt((corners[i, 0] - obs_x)**2 + (corners[i, 1] - obs_y)**2)
        if dist < threshold:
            return True
    
    return False

def check_collision(trajectory, obstacles, vehicle_length, vehicle_width):
    """
    Check if trajectory collides with obstacles
    Returns: True if collision, False otherwise
    """
    # If no obstacles, no collision
    if obstacles.shape[0] == 0:
        return False
    
    # Check each point in trajectory
    for i in range(trajectory.shape[0]):
        x = trajectory[i, 0]
        y = trajectory[i, 1]
        yaw = trajectory[i, 2]
        
        # Get vehicle corners
        corners = get_vehicle_corners(x, y, yaw, vehicle_length, vehicle_width)
        
        # Check if any corner is too close to any obstacle
        for j in range(obstacles.shape[0]):
            # Simple distance check for efficiency
            if is_point_too_close(corners, obstacles[j, 0], obstacles[j, 1], vehicle_width/2):
                return True
                
    return False

def calc_obstacle_cost(trajectory, obstacles, safety_radius):
    """
    Calculate obstacle cost
    Returns: cost value (inf if collision, otherwise a value >= 0)
    """
    # If no obstacles, return 0 cost
    if obstacles.shape[0] == 0:
        return 0.0
    
    min_dist = float('inf')
    
    # Check minimum distance to any obstacle
    for i in range(trajectory.shape[0]):
        for j in range(obstacles.shape[0]):
            dist = np.sqrt((trajectory[i, 0] - obstacles[j, 0])**2 + 
                          (trajectory[i, 1] - obstacles[j, 1])**2)
            if dist < min_dist:
                min_dist = dist
    
    # If too close to obstacle, return infinite cost
    if min_dist < safety_radius:
        return float('inf')
    
    # Otherwise return cost inverse proportional to distance
    # The closer to obstacle, the higher the cost
    return np.exp(safety_radius - min_dist) if min_dist < 2*safety_radius else 0.0 