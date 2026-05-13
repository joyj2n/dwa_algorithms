# cython: language_level=3
# distutils: language = c++

import numpy as np
cimport numpy as np
from libc.math cimport sin, cos, atan2, fabs, sqrt, M_PI

# Type definitions for better performance
ctypedef np.float64_t DTYPE_t

# Constants
cdef double MAX_SPEED = 5.0  # maximum speed [m/s]
cdef double MIN_SPEED = 0.0  # minimum speed [m/s]
cdef double MAX_ACCEL = 5.0  # maximum acceleration [m/s²]
cdef double MAX_DYAW_RATE = 2.0  # maximum angular velocity [rad/s]
cdef double MAX_DELTA = 0.6  # maximum steering angle [rad]
cdef double VEHICLE_LENGTH = 0.3  # vehicle length [m] - F1TENTH car
cdef double VEHICLE_WIDTH = 0.2  # vehicle width [m] - F1TENTH car

# DWA parameters
cdef double HEADING_COST_GAIN = 0.8
cdef double VELOCITY_COST_GAIN = 0.3
cdef double OBSTACLE_COST_GAIN = 1.5
cdef double PATH_COST_GAIN = 0.8
cdef double DT = 0.1  # time step [s]
cdef double PREDICT_TIME = 2.0  # prediction horizon [s]

# Dynamic window calculation
cpdef tuple calculate_dynamic_window(double v, double w, double config_max_accel, double config_max_dyaw_rate, 
                                    double config_max_speed, double config_min_speed, double config_max_delta):
    """
    Calculate dynamic window based on current state and vehicle constraints
    """
    cdef double Vs_min = max(config_min_speed, v - config_max_accel * DT)
    cdef double Vs_max = min(config_max_speed, v + config_max_accel * DT)
    cdef double Vw_min = max(-config_max_dyaw_rate, w - config_max_dyaw_rate * DT)
    cdef double Vw_max = min(config_max_dyaw_rate, w + config_max_dyaw_rate * DT)
    
    return Vs_min, Vs_max, Vw_min, Vw_max

# Motion model for state propagation
cpdef tuple motion(double x, double y, double yaw, double v, double w, double dt):
    """
    Motion model for state propagation
    """
    cdef double x_next = x + v * cos(yaw) * dt
    cdef double y_next = y + v * sin(yaw) * dt
    cdef double yaw_next = yaw + w * dt
    
    return x_next, y_next, yaw_next, v, w

# Calculate obstacle cost from scan data
cpdef double calc_obstacle_cost(double x, double y, double yaw, np.ndarray[DTYPE_t, ndim=1] laser_ranges, 
                              np.ndarray[DTYPE_t, ndim=1] laser_angles, double min_range):
    """
    Calculate obstacle cost from lidar scan data
    """
    cdef int i
    cdef double angle, r_x, r_y, dist
    cdef double min_dist = 100.0
    cdef int n_ranges = laser_ranges.shape[0]
    
    for i in range(n_ranges):
        if laser_ranges[i] < min_range:
            angle = laser_angles[i] + yaw
            r_x = x + laser_ranges[i] * cos(angle)
            r_y = y + laser_ranges[i] * sin(angle)
            dist = sqrt((r_x - x)**2 + (r_y - y)**2)
            
            if dist < min_dist:
                min_dist = dist
    
    # Return high cost if near obstacle, low cost if far from obstacle
    if min_dist < 0.2:  # Collision threshold
        return float('inf')
    elif min_dist < 1.0:
        return 1.0 / min_dist
    else:
        return 0.0

# Calculate the heading cost
cpdef double calc_heading_cost(double x, double y, double goal_x, double goal_y, double theta):
    """
    Calculate heading cost - how well the vehicle is pointing towards the goal
    """
    cdef double goal_angle = atan2(goal_y - y, goal_x - x)
    cdef double heading_error = fabs(goal_angle - theta)
    
    # Normalize to [0, pi]
    if heading_error > M_PI:
        heading_error = 2.0 * M_PI - heading_error
    
    return heading_error

# Calculate velocity cost - reward higher velocities
cpdef double calc_velocity_cost(double v, double max_speed):
    """
    Calculate velocity cost - reward higher velocities
    """
    return max_speed - v

# Calculate closest point to global path
cpdef double calc_path_cost(double x, double y, np.ndarray[DTYPE_t, ndim=2] global_path):
    """
    Calculate path cost - how far the vehicle is from the global path
    """
    cdef int i
    cdef double min_dist = float('inf')
    cdef double dist
    cdef int path_length = global_path.shape[0]
    
    for i in range(path_length):
        dist = sqrt((global_path[i, 0] - x)**2 + (global_path[i, 1] - y)**2)
        if dist < min_dist:
            min_dist = dist
    
    return min_dist

# DWA core algorithm
cpdef tuple dwa_control(double x, double y, double yaw, double v, double w,
                       np.ndarray[DTYPE_t, ndim=2] global_path, double goal_x, double goal_y,
                       np.ndarray[DTYPE_t, ndim=1] laser_ranges, np.ndarray[DTYPE_t, ndim=1] laser_angles,
                       double min_range):
    """
    DWA control
    """
    # Calculate dynamic window
    cdef tuple dw = calculate_dynamic_window(v, w, MAX_ACCEL, MAX_DYAW_RATE, MAX_SPEED, MIN_SPEED, MAX_DELTA)
    cdef double Vs_min = dw[0]
    cdef double Vs_max = dw[1]
    cdef double Vw_min = dw[2]
    cdef double Vw_max = dw[3]
    
    cdef double min_cost = float('inf')
    cdef double best_v = 0.0
    cdef double best_w = 0.0
    cdef double x_pred, y_pred, yaw_pred, v_pred, w_pred
    cdef double heading_cost, velocity_cost, obstacle_cost, path_cost, final_cost
    cdef int step
    cdef int n_steps = int(PREDICT_TIME / DT)
    
    # Sample from dynamic window with 0.1 resolution
    cdef double v_resolution = 0.1
    cdef double w_resolution = 0.1
    
    cdef double v_tmp
    cdef double w_tmp
    
    v_tmp = Vs_min
    while v_tmp <= Vs_max:
        w_tmp = Vw_min
        while w_tmp <= Vw_max:
            # Predict trajectory with current v, w
            x_pred = x
            y_pred = y
            yaw_pred = yaw
            v_pred = v_tmp
            w_pred = w_tmp
            
            heading_cost = 0.0
            velocity_cost = 0.0
            obstacle_cost = 0.0
            path_cost = 0.0
            
            # Initialize cost variables
            obstacle_cost = 0.0
            
            # Simulate trajectory
            for step in range(n_steps):
                x_pred, y_pred, yaw_pred, v_pred, w_pred = motion(x_pred, y_pred, yaw_pred, v_pred, w_pred, DT)
                
                # Accumulate costs along trajectory
                obstacle_cost += calc_obstacle_cost(x_pred, y_pred, yaw_pred, laser_ranges, laser_angles, min_range)
                
                if step == n_steps - 1:  # Only evaluate these costs at final position
                    heading_cost = calc_heading_cost(x_pred, y_pred, goal_x, goal_y, yaw_pred)
                    velocity_cost = calc_velocity_cost(v_pred, MAX_SPEED)
                    path_cost = calc_path_cost(x_pred, y_pred, global_path)
            
            # Infinite cost if collision detected
            if obstacle_cost >= float('inf'):
                w_tmp += w_resolution
                continue
            
            # Calculate final cost
            final_cost = (HEADING_COST_GAIN * heading_cost +
                          VELOCITY_COST_GAIN * velocity_cost +
                          OBSTACLE_COST_GAIN * obstacle_cost / n_steps +
                          PATH_COST_GAIN * path_cost)
            
            # Update best trajectory
            if final_cost < min_cost:
                min_cost = final_cost
                best_v = v_tmp
                best_w = w_tmp
            
            w_tmp += w_resolution
        v_tmp += v_resolution
    
    # Return the best control values
    return best_v, best_w

# Stanley controller implementation
cpdef double stanley_control(double x, double y, double yaw, double v,
                           np.ndarray[DTYPE_t, ndim=2] global_path, double k_gain=1.0):
    """
    Stanley controller for path tracking
    """
    cdef int idx = 0
    cdef double min_dist = float('inf')
    cdef double dist
    cdef int path_size = global_path.shape[0]
    cdef int i
    
    # Find nearest point on the path
    for i in range(path_size):
        dist = sqrt((global_path[i, 0] - x)**2 + (global_path[i, 1] - y)**2)
        if dist < min_dist:
            min_dist = dist
            idx = i
    
    # Avoid array out of bounds
    if idx + 1 >= path_size:
        idx = path_size - 2
    
    # Calculate path heading
    cdef double path_x = global_path[idx, 0]
    cdef double path_y = global_path[idx, 1]
    cdef double next_x = global_path[idx + 1, 0]
    cdef double next_y = global_path[idx + 1, 1]
    cdef double path_yaw = atan2(next_y - path_y, next_x - path_x)
    
    # Cross-track error
    cdef double front_axle_x = x + VEHICLE_LENGTH * cos(yaw)
    cdef double front_axle_y = y + VEHICLE_LENGTH * sin(yaw)
    
    # Calculate nearest point from the front axle
    min_dist = float('inf')
    idx = 0
    for i in range(path_size):
        dist = sqrt((global_path[i, 0] - front_axle_x)**2 + (global_path[i, 1] - front_axle_y)**2)
        if dist < min_dist:
            min_dist = dist
            idx = i
    
    # Calculate the cross-track error (lateral error)
    cdef double dx = front_axle_x - global_path[idx, 0]
    cdef double dy = front_axle_y - global_path[idx, 1]
    
    # Calculate the heading error (angle difference)
    cdef double heading_error = path_yaw - yaw
    
    # Normalize heading error
    if heading_error > M_PI:
        heading_error -= 2.0 * M_PI
    elif heading_error < -M_PI:
        heading_error += 2.0 * M_PI
    
    # Calculate the direction of the lateral error
    cdef double cross_track_error = atan2(dy, dx) - path_yaw
    if fabs(cross_track_error) > M_PI/2.0:
        cross_track_error = -min_dist  # Error sign: negative -> car is on the left of the path
    else:
        cross_track_error = min_dist  # Error sign: positive -> car is on the right of the path
    
    # Stanley steering control law
    cdef double yaw_term = heading_error
    cdef double cte_term = atan2(k_gain * cross_track_error, max(v, 0.1))  # Avoid division by zero
    cdef double steering_angle = yaw_term + cte_term
    
    # Limit steering angle
    if steering_angle > MAX_DELTA:
        steering_angle = MAX_DELTA
    elif steering_angle < -MAX_DELTA:
        steering_angle = -MAX_DELTA
    
    return steering_angle