# cython: language_level=3, boundscheck=False, wraparound=False, nonecheck=False, cdivision=True
"""
DWA Core implementation in Cython for improved performance.
This file contains performance-critical components of the DWA algorithm.
"""

import numpy as np
cimport numpy as np
from libc.math cimport cos, sin, tan, atan2, fabs, M_PI, sqrt, exp

# Declare numpy data types
DTYPE = np.float64
ctypedef np.float64_t DTYPE_t

def normalize_angle(double angle):
    """Normalize angle to [-pi, pi]"""
    cdef double normalized_angle = angle
    while normalized_angle > M_PI:
        normalized_angle -= 2.0 * M_PI
    while normalized_angle < -M_PI:
        normalized_angle += 2.0 * M_PI
    return normalized_angle

def motion(np.ndarray[DTYPE_t, ndim=1] x, 
           np.ndarray[DTYPE_t, ndim=1] u, 
           double dt, 
           double wheelbase, 
           double max_speed, 
           double min_speed):
    """
    Bicycle model motion simulation
    x: [x(m), y(m), yaw(rad), v(m/s)]
    u: [a(m/s²), delta(rad)]
    """
    cdef np.ndarray[DTYPE_t, ndim=1] x_new = np.zeros(4, dtype=DTYPE)
    
    # Copy input state
    x_new[0] = x[0]  # x
    x_new[1] = x[1]  # y
    x_new[2] = x[2]  # yaw
    x_new[3] = x[3]  # v
    
    # Bicycle model equation
    x_new[0] += x_new[3] * cos(x_new[2]) * dt
    x_new[1] += x_new[3] * sin(x_new[2]) * dt
    x_new[2] += x_new[3] * tan(u[1]) / wheelbase * dt
    x_new[3] += u[0] * dt
    
    # Speed limit
    if x_new[3] > max_speed:
        x_new[3] = max_speed
    elif x_new[3] < min_speed:
        x_new[3] = min_speed
    
    # Normalize yaw angle
    x_new[2] = normalize_angle(x_new[2])
    
    return x_new

def calc_dynamic_window(np.ndarray[DTYPE_t, ndim=1] x, 
                        double v_current, 
                        double delta_current,
                        double min_speed,
                        double max_speed,
                        double min_steering,
                        double max_steering,
                        double max_accel,
                        double max_steering_rate,
                        double predict_time):
    """
    Calculate dynamic window
    Returns: [v_min, v_max, delta_min, delta_max]
    """
    cdef np.ndarray[DTYPE_t, ndim=1] dw = np.zeros(4, dtype=DTYPE)
    
    # Speed range
    cdef double v_min = min_speed
    cdef double v_max = max_speed
    cdef double v_delta = max_accel * predict_time
    
    # Dynamic constraints on velocity
    dw[0] = max(v_min, v_current - v_delta)  # v_lower
    dw[1] = min(v_max, v_current + v_delta)  # v_upper
    
    # Steering angle limit
    cdef double delta_min = min_steering
    cdef double delta_max = max_steering
    
    # Steering rate limit
    cdef double d_delta = max_steering_rate * predict_time
    
    # Dynamic constraints on steering
    dw[2] = max(delta_min, delta_current - d_delta)  # delta_lower
    dw[3] = min(delta_max, delta_current + d_delta)  # delta_upper
    
    return dw

def calc_trajectory(np.ndarray[DTYPE_t, ndim=1] x_init, 
                   double v, 
                   double delta, 
                   double predict_time,
                   double dt,
                   double wheelbase,
                   double max_speed,
                   double min_speed):
    """
    Predict trajectory with given speed and steering angle
    Returns: trajectory array of shape (n_steps, 4) where each row is [x, y, yaw, v]
    """
    cdef int n_steps = int(predict_time / dt) + 1
    cdef np.ndarray[DTYPE_t, ndim=2] trajectory = np.zeros((n_steps, 4), dtype=DTYPE)
    
    # Initial state
    cdef np.ndarray[DTYPE_t, ndim=1] x = x_init.copy()
    cdef np.ndarray[DTYPE_t, ndim=1] u = np.array([0.0, delta], dtype=DTYPE)
    
    # Set initial velocity at first step
    x[3] = v
    
    # First point in trajectory is initial state
    trajectory[0, :] = x
    
    # Generate trajectory
    cdef int i
    for i in range(1, n_steps):
        x = motion(x, u, dt, wheelbase, max_speed, min_speed)
        trajectory[i, :] = x
    
    return trajectory

def calc_to_goal_cost(np.ndarray[DTYPE_t, ndim=2] trajectory, 
                     np.ndarray[DTYPE_t, ndim=1] goal):
    """
    Calculate heading cost to goal
    Returns: normalized cost (0-1)
    """
    cdef double traj_heading = trajectory[-1, 2]
    cdef double goal_heading = atan2(goal[1] - trajectory[-1, 1],
                                    goal[0] - trajectory[-1, 0])
    
    cdef double angle_diff = fabs(normalize_angle(traj_heading - goal_heading))
    
    # Normalize to 0-1 range
    return angle_diff / M_PI

def calc_speed_cost(double v, double max_speed):
    """
    Calculate speed cost (lower is better)
    Returns: normalized cost (0-1)
    """
    return 1.0 - (v / max_speed)

def check_collision(np.ndarray[DTYPE_t, ndim=2] trajectory, 
                   np.ndarray[DTYPE_t, ndim=2] obstacles,
                   double vehicle_length,
                   double vehicle_width):
    """
    Check if trajectory collides with obstacles
    Returns: True if collision, False otherwise
    """
    cdef int i, j
    cdef double x, y, yaw
    cdef np.ndarray[DTYPE_t, ndim=2] corners
    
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

def get_vehicle_corners(double x, double y, double yaw, double length, double width):
    """
    Get the four corners of the vehicle
    Returns: corners array of shape (4, 2)
    """
    cdef np.ndarray[DTYPE_t, ndim=2] corners = np.zeros((4, 2), dtype=DTYPE)
    
    cdef double cos_yaw = cos(yaw)
    cdef double sin_yaw = sin(yaw)
    cdef double half_length = length / 2.0
    cdef double half_width = width / 2.0
    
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

def is_point_too_close(np.ndarray[DTYPE_t, ndim=2] corners, 
                      double obs_x, 
                      double obs_y, 
                      double threshold):
    """
    Check if obstacle point is too close to any vehicle corner
    """
    cdef int i
    cdef double dist
    
    for i in range(4):
        dist = sqrt((corners[i, 0] - obs_x)**2 + (corners[i, 1] - obs_y)**2)
        if dist < threshold:
            return True
    
    return False

def calc_obstacle_cost(np.ndarray[DTYPE_t, ndim=2] trajectory, 
                      np.ndarray[DTYPE_t, ndim=2] obstacles,
                      double safety_radius):
    """
    Calculate obstacle cost
    Returns: cost value (inf if collision, otherwise a value >= 0)
    """
    # If no obstacles, return 0 cost
    if obstacles.shape[0] == 0:
        return 0.0
    
    cdef double min_dist = 1000000.0  # Large initial value
    cdef double dist
    cdef int i, j
    
    # Check minimum distance to any obstacle
    for i in range(trajectory.shape[0]):
        for j in range(obstacles.shape[0]):
            dist = sqrt((trajectory[i, 0] - obstacles[j, 0])**2 + 
                        (trajectory[i, 1] - obstacles[j, 1])**2)
            if dist < min_dist:
                min_dist = dist
    
    # If too close to obstacle, return infinite cost
    if min_dist < safety_radius:
        return float('inf')
    
    # Otherwise return cost inverse proportional to distance
    # The closer to obstacle, the higher the cost
    return exp(safety_radius - min_dist) if min_dist < 2*safety_radius else 0.0 