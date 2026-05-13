# distutils: language = c++
# cython: boundscheck=False, wraparound=False, nonecheck=False, cdivision=True
# cython: language_level=3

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

import numpy as np
cimport numpy as np
from libc.math cimport sqrt, pow, cos, sin, atan2, fabs, M_PI, INFINITY, exp, isnan
from libcpp.vector cimport vector
from scipy.spatial import cKDTree

# ARM Neon SIMD 최적화를 위한 설정
IF UNAME_MACHINE == 'aarch64':
    cdef extern from "arm_neon.h":
        ctypedef float float32x4_t
        float32x4_t vld1q_f32(const float* ptr)
        float32x4_t vaddq_f32(float32x4_t a, float32x4_t b)
        float32x4_t vmulq_f32(float32x4_t a, float32x4_t b)
        float32x4_t vdupq_n_f32(float val)
        void vst1q_f32(float* ptr, float32x4_t val)

# Define C types for numpy arrays
ctypedef np.float64_t DTYPE_t
np.import_array()

# 장애물 충돌 검사를 위한 최적화된 구조체
ctypedef struct Obstacle:
    float x
    float y

# 자동차 궤적 구조체 - 메모리 접근 패턴 최적화
ctypedef struct TrajectoryPoint:
    float x
    float y
    float yaw
    float v

# 미리 메모리를 할당하여 재사용하는 궤적 캐시
cdef class TrajCache:
    cdef:
        public int max_trajs
        public int max_points
        public np.ndarray traj_array
        public bint is_initialized
    
    def __init__(self, int max_trajs=500, int max_points=100):
        self.max_trajs = max_trajs
        self.max_points = max_points
        self.traj_array = np.zeros((max_trajs, max_points, 4), dtype=np.float32)
        self.is_initialized = True

cdef class DWAController:
    """Dynamic Window Approach controller for vehicle path planning and control"""
    cdef:
        # Configuration parameters
        public int look_ahead_point
        public double max_speed_ms, min_speed_ms, max_accel_ms
        public double max_steering_rad, min_steering_rad, max_steering_rate_rad
        public double wheelbase
        public int num_speed_sample, num_steering_sample
        public double predict_time, dt
        public double weight_to_goal, weight_speed, weight_obstacle, weight_smooth
        public double steer_window_rad, velocity_window_ms
        public double grid_size, grid_forward_range, grid_backward_range, grid_side_range
        
        # State variables
        public double current_x, current_y, current_yaw, current_v, current_steering
        public np.ndarray global_path
        public int closest_wp_idx
        public np.ndarray obstacles
        public object obstacle_grid
        
        # 메모리 최적화
        TrajCache traj_cache
        vector[Obstacle] obstacle_list
        float* cost_buffer
        int cost_buffer_size
        
    def __init__(self, int look_ahead_point, 
                 double max_speed_ms,
                 double min_speed_ms,
                 double max_accel_ms,
                 double max_steering_rad,
                 double min_steering_rad,
                 double max_steering_rate_rad,
                 double wheelbase,
                 int num_speed_sample,
                 int num_steering_sample,
                 double predict_time,
                 double dt,
                 double weight_to_goal,
                 double weight_speed,
                 double weight_obstacle,
                 double steer_window_rad,
                 double velocity_window_ms,
                 double grid_size,
                 double grid_forward_range,
                 double grid_backward_range,
                 double grid_side_range):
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
        
        # 메모리 최적화 초기화
        self.traj_cache = TrajCache(500, 100)
        self.cost_buffer_size = 500
        self.cost_buffer = <float*> malloc(self.cost_buffer_size * sizeof(float))
        if not self.cost_buffer:
            raise MemoryError("Failed to allocate cost buffer")
    
    def __dealloc__(self):
        if self.cost_buffer:
            free(self.cost_buffer)
    
    cdef motion_model(self, double[:] x, double[:] u, double dt):
        """
        Vehicle motion model simulation (bicycle model)
        x: [x(m), y(m), yaw(rad), v(m/s)]
        u: [a(m/s²), delta(rad)]
        """
        # Bicycle model equations
        x[0] += x[3] * cos(x[2]) * dt
        x[1] += x[3] * sin(x[2]) * dt
        x[2] += x[3] * tan(u[1]) / self.wheelbase * dt
        x[3] += u[0] * dt
        
        # Speed limit
        if x[3] > self.max_speed_ms:
            x[3] = self.max_speed_ms
        elif x[3] < self.min_speed_ms:
            x[3] = self.min_speed_ms
        
        # Normalize yaw angle
        x[2] = self.normalize_angle(x[2])
        return x
    
    def motion(self, np.ndarray[DTYPE_t, ndim=1] x, np.ndarray[DTYPE_t, ndim=1] u, double dt):
        """Python wrapper for motion_model"""
        return np.asarray(self.motion_model(x, u, dt))
    
    def calc_dynamic_window(self, np.ndarray[DTYPE_t, ndim=1] x, double v_current, double delta_current):
        """
        Calculate possible speed and steering angle range considering dynamic constraints and current state
        Returns [v_lower, v_upper, delta_lower, delta_upper]
        """
        cdef double v_min = self.min_speed_ms
        cdef double v_max = self.max_speed_ms
        cdef double v_delta = self.max_accel_ms * self.predict_time
        cdef double v_lower = max(v_min, v_current - v_delta)
        cdef double v_upper = min(v_max, v_current + v_delta)
        
        # Steering angle limit
        cdef double delta_min = self.min_steering_rad
        cdef double delta_max = self.max_steering_rad
        
        # Steering rate limit
        cdef double d_delta = self.max_steering_rate_rad * self.predict_time
        cdef double delta_lower = max(delta_min, delta_current - d_delta)
        cdef double delta_upper = min(delta_max, delta_current + d_delta)
        
        return [v_lower, v_upper, delta_lower, delta_upper]
    
    def calc_to_goal_cost(self, np.ndarray[DTYPE_t, ndim=2] trajectory, np.ndarray[DTYPE_t, ndim=1] goal):
        """
        Calculate heading cost based on the trajectory's heading relative to the goal
        Returns a cost value normalized to 0-1 range
        """
        cdef double traj_heading = trajectory[-1, 2]
        cdef double goal_heading = atan2(goal[1] - trajectory[-1, 1], goal[0] - trajectory[-1, 0])
        cdef double angle_diff = fabs(self.normalize_angle(traj_heading - goal_heading))
        
        # Normalize to 0~1 range
        return angle_diff / M_PI
    
    def calc_obstacle_cost(self, np.ndarray[DTYPE_t, ndim=2] trajectory, np.ndarray obstacles):
        """
        Calculate obstacle cost based on distance to obstacles
        Returns a cost value (infinite if collision detected)
        """
        if obstacles is None or len(obstacles) == 0:
            return 0.0
        
        # Check for collision
        if self.check_collision(trajectory, obstacles):
            return INFINITY
        
        # Calculate cost based on minimum distance to obstacles
        cdef double SAFETY_RADIUS = 2.0  # Safety radius (m)
        cdef double VEHICLE_WIDTH = 0.3  # Vehicle width (m) - F1TENTH car is narrower than regular car
        
        # Use KD-tree for efficient nearest neighbor search
        obstacles_array = np.array(obstacles)
        obstacle_tree = cKDTree(obstacles_array)
        traj_points = trajectory[:, 0:2]
        
        distances, _ = obstacle_tree.query(traj_points, k=1)
        min_dist = np.min(distances)
        
        if min_dist < SAFETY_RADIUS + VEHICLE_WIDTH/2:
            return exp(SAFETY_RADIUS - min_dist)
        return 0.0
    
    def calc_speed_cost(self, double v):
        """
        Calculate speed cost - lower when speed is closer to maximum speed
        Returns a cost value normalized to 0-1 range
        """
        return 1.0 - (v / self.max_speed_ms)
    
    def calc_trajectory(self, np.ndarray[DTYPE_t, ndim=1] x_init, double v, double delta, double predict_time):
        """
        Predict trajectory with given speed and steering angle
        Returns a 2D array where each row is [x, y, yaw, v]
        """
        cdef np.ndarray[DTYPE_t, ndim=1] x = np.array(x_init, dtype=np.float64)
        cdef np.ndarray[DTYPE_t, ndim=2] trajectory = np.array([x])
        cdef double time = 0.0
        cdef np.ndarray[DTYPE_t, ndim=1] u = np.array([0.0, delta], dtype=np.float64)
        
        while time <= predict_time:
            # Assign v to x[3] only at first step
            if time == 0:
                x[3] = v
                
            x = self.motion(x, u, self.dt)
            trajectory = np.vstack((trajectory, x))
            time += self.dt
        
        return trajectory
    
    def calc_control_and_trajectory_with_candidates(self, np.ndarray[DTYPE_t, ndim=1] x, list dw, int target_idx, np.ndarray obstacles):
        """
        Calculate optimal control input and trajectory + return all candidate trajectories
        Returns (best_u, best_trajectory, all_trajectories, cost_components)
        """
        cdef np.ndarray[DTYPE_t, ndim=1] x_init = np.array(x, dtype=np.float64)
        cdef double min_cost = INFINITY
        cdef list best_u = [0.0, 0.0]
        cdef list cost_components = [0.0, 0.0, 0.0]  # [to_goal, speed, obstacle]
        cdef np.ndarray[DTYPE_t, ndim=2] best_trajectory = np.array([x_init])
        cdef list all_trajectories = []
        
        # Dynamic window
        cdef double v_min = dw[0]
        cdef double v_max = dw[1]
        cdef double delta_min = dw[2]
        cdef double delta_max = dw[3]
        
        # Speed sampling
        cdef np.ndarray[DTYPE_t, ndim=1] v_samples = np.linspace(v_min, v_max, self.num_speed_sample)
        
        # Steering angle sampling
        cdef np.ndarray[DTYPE_t, ndim=1] delta_samples = np.linspace(delta_min, delta_max, self.num_steering_sample)
        
        # For efficient distance calculations
        cdef object obstacle_distance_map = None
        if self.obstacle_grid is None and obstacles is not None and len(obstacles) > 0:
            obstacle_array = np.array(obstacles)
            obstacle_tree = cKDTree(obstacle_array)
            
            grid_size = self.grid_size
            x_range = [-self.grid_backward_range, self.grid_forward_range]
            y_range = [-self.grid_side_range, self.grid_side_range]
            
            x_grid = np.arange(x_range[0], x_range[1], grid_size)
            y_grid = np.arange(y_range[0], y_range[1], grid_size)
            xx, yy = np.meshgrid(x_grid, y_grid)
            
            grid_points_local = np.vstack([xx.ravel(), yy.ravel()]).T
            grid_points_global = self.local_to_global(grid_points_local)
            
            distances, _ = obstacle_tree.query(grid_points_global)
            obstacle_distance_map = {
                'points': grid_points_global,
                'distances': distances,
                'grid_size': grid_size,
                'x_range': x_range,
                'y_range': y_range
            }
        
        cdef list all_trajectories_with_params = []
        cdef double v, delta, to_goal_cost, speed_cost, ob_cost, final_cost
        cdef np.ndarray[DTYPE_t, ndim=2] trajectory
        
        # Calculate all possible trajectories
        for v in v_samples:
            for delta in delta_samples:
                # Calculate trajectory
                trajectory = self.calc_trajectory(x_init, v, delta, self.predict_time)
                
                # Save candidate trajectory with parameters
                all_trajectories_with_params.append((trajectory, v, delta))
                all_trajectories.append(trajectory)
        
        # Find the best trajectory
        for i, (trajectory, v, delta) in enumerate(all_trajectories_with_params):
            # Heading to goal cost
            to_goal_cost = self.calc_to_goal_cost(trajectory, self.global_path[target_idx])
            
            # Speed cost
            speed_cost = self.calc_speed_cost(v)
            
            # Obstacle cost
            if self.obstacle_grid is not None:
                ob_cost = self.calc_obstacle_cost_from_grid(trajectory)
            else:
                # Use pre-calculated map or direct obstacle check
                if obstacle_distance_map is not None:
                    ob_cost = self.calc_obstacle_cost_from_map(trajectory, obstacle_distance_map)
                else:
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
        
        # If no valid path, use safe default value
        if min_cost == INFINITY:
            best_u = [max(self.min_speed_ms, self.current_v * 0.8), self.current_steering]
            best_trajectory = self.calc_trajectory(x_init, best_u[0], best_u[1], self.predict_time)
            cost_components = [INFINITY, 0, 0]
        
        return best_u, best_trajectory, all_trajectories, cost_components
    
    def normalize_angle(self, double angle):
        """Normalize angle to [-pi, pi]"""
        while angle > M_PI:
            angle -= 2.0 * M_PI
        while angle < -M_PI:
            angle += 2.0 * M_PI
        return angle
    
    def update(self, list current_pose, double current_yaw, double current_v, double current_steering, 
              np.ndarray global_path, int closest_wp_idx, np.ndarray obstacles, object obstacle_grid=None):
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
        if self.global_path is None or self.closest_wp_idx is None:
            return 0.0, 0.0, None, [], [INFINITY, 0, 0, 0]  # If no path, return stop + empty trajectory
        
        cdef np.ndarray[DTYPE_t, ndim=1] x = np.array([self.current_x, self.current_y, self.current_yaw, self.current_v], dtype=np.float64)
        
        # Set target point
        cdef int target_idx = min(self.closest_wp_idx + self.look_ahead_point, len(self.global_path) - 1)
        
        # Calculate dynamic window based on current state
        cdef list dw = self.calc_dynamic_window(x, self.current_v, self.current_steering)
        
        # Calculate optimal control input and trajectory + save all candidate trajectories
        cdef tuple result = self.calc_control_and_trajectory_with_candidates(
            x=x,
            dw=dw,
            target_idx=target_idx,
            obstacles=self.obstacles
        )
        
        cdef list u = result[0]
        cdef np.ndarray best_trajectory = result[1]
        cdef list all_trajectories = result[2]
        cdef list cost = result[3]
        
        # Extract target speed and steering angle
        cdef double v_target = u[0]  # Target speed 
        cdef double delta = u[1]     # Target steering angle (rad)
        
        # Safety limit
        v_target = max(min(v_target, self.max_speed_ms), self.min_speed_ms)
        delta = max(min(delta, self.max_steering_rad), self.min_steering_rad)
        delta = self.normalize_angle(delta)
        
        return v_target, delta, best_trajectory, all_trajectories, cost
    
    def local_to_global(self, np.ndarray points_local):
        """Convert local coordinates to global coordinates"""
        if not isinstance(points_local, np.ndarray):
            points_local = np.array(points_local)
        
        cdef double cos_yaw = cos(self.current_yaw)
        cdef double sin_yaw = sin(self.current_yaw)
        
        cdef np.ndarray points_global = np.zeros_like(points_local)
        points_global[:, 0] = points_local[:, 0] * cos_yaw - points_local[:, 1] * sin_yaw + self.current_x
        points_global[:, 1] = points_local[:, 0] * sin_yaw + points_local[:, 1] * cos_yaw + self.current_y
        
        return points_global
    
    def global_to_local(self, np.ndarray points_global):
        """Convert global coordinates to local coordinates"""
        if not isinstance(points_global, np.ndarray):
            points_global = np.array(points_global)
        
        cdef np.ndarray dx = points_global[:, 0] - self.current_x
        cdef np.ndarray dy = points_global[:, 1] - self.current_y
        
        cdef double cos_yaw = cos(-self.current_yaw)
        cdef double sin_yaw = sin(-self.current_yaw)
        
        cdef np.ndarray points_local = np.zeros_like(points_global)
        points_local[:, 0] = dx * cos_yaw - dy * sin_yaw
        points_local[:, 1] = dx * sin_yaw + dy * cos_yaw
        
        return points_local
    
    def calc_obstacle_cost_from_grid(self, np.ndarray trajectory):
        """Calculate obstacle cost using grid map"""
        if self.obstacle_grid is None:
            return 0.0
        
        # This would be implemented based on your grid structure
        # For simplicity, we'll return 0 here
        return 0.0
    
    def calc_obstacle_cost_from_map(self, np.ndarray trajectory, dict obstacle_distance_map):
        """Calculate obstacle cost using pre-computed distance map"""
        if obstacle_distance_map is None:
            return 0.0
            
        # Extract trajectory points
        cdef np.ndarray traj_points = trajectory[:, 0:2]
        
        # Get minimum distance to obstacles
        cdef np.ndarray points = obstacle_distance_map['points']
        cdef np.ndarray distances = obstacle_distance_map['distances']
        cdef double grid_size = obstacle_distance_map['grid_size']
        
        # Find nearest grid point for each trajectory point
        cdef np.ndarray min_dists = np.ones(len(traj_points)) * INFINITY
        
        # For each trajectory point, find the closest grid point and get its obstacle distance
        for i in range(len(traj_points)):
            dist_to_grid = np.sum((points - traj_points[i])**2, axis=1)
            closest_idx = np.argmin(dist_to_grid)
            min_dists[i] = distances[closest_idx]
        
        cdef double min_dist = np.min(min_dists)
        
        # Calculate cost based on distance to closest obstacle
        cdef double SAFETY_RADIUS = 2.0  # Safety radius (m)
        cdef double VEHICLE_WIDTH = 0.3  # Vehicle width (m)
        
        if min_dist < SAFETY_RADIUS + VEHICLE_WIDTH/2:
            return exp(SAFETY_RADIUS - min_dist)
        return 0.0
    
    def check_collision(self, np.ndarray trajectory, np.ndarray obstacles):
        """Check if trajectory collides with obstacles"""
        if obstacles is None or len(obstacles) == 0:
            return False
        
        # For F1TENTH car, simplified collision check using circle approximation
        cdef double SAFETY_DIST = 0.2  # Safety distance around vehicle (m)
        cdef double VEHICLE_RADIUS = 0.15  # Approximate vehicle radius (m)
        cdef double threshold = SAFETY_DIST + VEHICLE_RADIUS
        
        # For optimization, build KD-tree once
        obstacle_tree = cKDTree(obstacles)
        
        # Check each point in the trajectory
        for i in range(len(trajectory)):
            position = trajectory[i, 0:2]
            
            # Query the closest obstacle
            distance, _ = obstacle_tree.query(position, k=1)
            
            # Check if distance is less than threshold
            if distance < threshold:
                return True
                
        return False 