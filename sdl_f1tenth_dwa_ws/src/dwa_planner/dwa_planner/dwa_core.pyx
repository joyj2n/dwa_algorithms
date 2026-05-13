# distutils: language = c
# cython: language_level=3
# cython: boundscheck=False
# cython: wraparound=False
# cython: cdivision=True

import numpy as np
cimport numpy as np
from libc.math cimport sin, cos, atan2, fabs, sqrt, M_PI

# Define a numeric type for better compatibility
ctypedef double DTYPE_t

# DWA parameters
cdef DTYPE_t MAX_SPEED = 5.0  # maximum speed [m/s]
cdef DTYPE_t MIN_SPEED = 0.0  # minimum speed [m/s]
cdef DTYPE_t MAX_ACCEL = 5.0  # maximum acceleration [m/s²]
cdef DTYPE_t MAX_DYAW_RATE = 2.0  # maximum angular velocity [rad/s]
cdef DTYPE_t MAX_DELTA = 0.6  # maximum steering angle [rad]
cdef DTYPE_t VEHICLE_LENGTH = 0.3  # vehicle length [m]
cdef DTYPE_t VEHICLE_WIDTH = 0.2  # vehicle width [m]
cdef DTYPE_t HEADING_COST_GAIN = 0.8  # heading cost weight
cdef DTYPE_t VELOCITY_COST_GAIN = 0.3  # velocity cost weight
cdef DTYPE_t OBSTACLE_COST_GAIN = 1.5  # obstacle cost weight
cdef DTYPE_t PATH_COST_GAIN = 0.8  # path cost weight
cdef DTYPE_t DT = 0.1  # time step [s]
cdef DTYPE_t PREDICT_TIME = 2.0  # prediction horizon [s]

def dwa_control(DTYPE_t x, DTYPE_t y, DTYPE_t yaw, DTYPE_t v, DTYPE_t w,
               np.ndarray[DTYPE_t, ndim=2] global_path, DTYPE_t goal_x, DTYPE_t goal_y,
               np.ndarray[DTYPE_t, ndim=1] laser_ranges, np.ndarray[DTYPE_t, ndim=1] laser_angles,
               DTYPE_t min_range):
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
    # All variable declarations at the top of the function
    cdef DTYPE_t vs_min
    cdef DTYPE_t vs_max
    cdef DTYPE_t ws_min
    cdef DTYPE_t ws_max
    cdef DTYPE_t best_v = 0.0
    cdef DTYPE_t best_w = 0.0
    cdef DTYPE_t min_cost = 1e10
    cdef DTYPE_t v_resolution = 0.1
    cdef DTYPE_t w_resolution = 0.1
    
    cdef DTYPE_t v_tmp
    cdef DTYPE_t w_tmp
    cdef DTYPE_t x_pred
    cdef DTYPE_t y_pred
    cdef DTYPE_t yaw_pred
    cdef DTYPE_t obstacle_cost
    cdef DTYPE_t heading_cost
    cdef DTYPE_t velocity_cost
    cdef DTYPE_t path_cost
    cdef DTYPE_t final_cost
    cdef DTYPE_t goal_angle
    
    # For the loops
    cdef int step
    cdef int i
    cdef bint collision
    cdef int n_steps = int(PREDICT_TIME / DT)
    cdef int global_path_len = global_path.shape[0]
    cdef int laser_len = laser_ranges.shape[0]
    
    # For obstacle checking
    cdef DTYPE_t min_dist
    cdef DTYPE_t angle
    cdef DTYPE_t r_x
    cdef DTYPE_t r_y
    cdef DTYPE_t dist
    
    # For path cost calculation
    cdef DTYPE_t min_path_dist
    cdef DTYPE_t dx
    cdef DTYPE_t dy
    
    # Calculate dynamic window
    vs_min = max(MIN_SPEED, v - MAX_ACCEL * DT)
    vs_max = min(MAX_SPEED, v + MAX_ACCEL * DT)
    ws_min = max(-MAX_DYAW_RATE, w - MAX_DYAW_RATE * DT)
    ws_max = min(MAX_DYAW_RATE, w + MAX_DYAW_RATE * DT)
    
    # Iterate over sampled velocities
    v_tmp = vs_min
    while v_tmp <= vs_max:
        w_tmp = ws_min
        while w_tmp <= ws_max:
            # Initialize trajectory
            x_pred = x
            y_pred = y
            yaw_pred = yaw
            obstacle_cost = 0
            collision = False
            
            # Simulate trajectory
            for step in range(n_steps):
                # Motion model
                x_pred = x_pred + v_tmp * cos(yaw_pred) * DT
                y_pred = y_pred + v_tmp * sin(yaw_pred) * DT
                yaw_pred = yaw_pred + w_tmp * DT
                
                # Obstacle check
                min_dist = 100.0
                
                for i in range(laser_len):
                    angle = laser_angles[i] + yaw
                    r_x = x_pred + laser_ranges[i] * cos(angle)
                    r_y = y_pred + laser_ranges[i] * sin(angle)
                    dist = sqrt((r_x - x_pred)**2 + (r_y - y_pred)**2)
                    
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
            goal_angle = atan2(goal_y - y_pred, goal_x - x_pred)
            heading_cost = fabs(goal_angle - yaw_pred)
            if heading_cost > M_PI:
                heading_cost = 2 * M_PI - heading_cost
            
            # Calculate velocity cost (prefer higher velocities)
            velocity_cost = MAX_SPEED - v_tmp
            
            # Calculate path cost (minimum distance to global path)
            min_path_dist = 1e10
                
            for i in range(global_path_len):
                dx = global_path[i, 0] - x_pred
                dy = global_path[i, 1] - y_pred
                dist = sqrt(dx*dx + dy*dy)
                if dist < min_path_dist:
                    min_path_dist = dist
            path_cost = min_path_dist
            
            # Calculate final cost
            final_cost = (HEADING_COST_GAIN * heading_cost +
                          VELOCITY_COST_GAIN * velocity_cost +
                          OBSTACLE_COST_GAIN * obstacle_cost / n_steps +
                          PATH_COST_GAIN * path_cost)
            
            # Update optimal control values
            if final_cost < min_cost:
                min_cost = final_cost
                best_v = v_tmp
                best_w = w_tmp
            
            w_tmp += w_resolution
        v_tmp += v_resolution
    
    return best_v, best_w