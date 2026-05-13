# cython: language_level=3, boundscheck=False, wraparound=False, nonecheck=False
# distutils: language = c++

import numpy as np
cimport numpy as np
from libc.math cimport cos, sin, tan, atan2, fabs, exp, M_PI, sqrt, INFINITY

# Define types for faster computation
ctypedef np.float64_t DTYPE_t
ctypedef np.int_t ITYPE_t

cdef class DWACore:
    cdef:
        # Basic parameters
        double wheelbase
        double max_speed_ms
        double min_speed_ms
        double max_accel_ms
        double max_steering_rad
        double min_steering_rad
        double max_steering_rate_rad
        int num_speed_sample
        int num_steering_sample
        double predict_time
        double dt
        
        # Cost weights
        double weight_to_goal
        double weight_speed
        double weight_obstacle
        
        # Dynamic window
        double steer_window_rad
        double velocity_window_ms
        
        # Obstacle grid
        double grid_size
        double grid_forward_range
        double grid_backward_range
        double grid_side_range
        
        # Vehicle parameters
        double vehicle_width
        double vehicle_length
        double obstacle_safety_distance

    def __init__(self, 
                 double wheelbase,
                 double max_speed_ms,
                 double min_speed_ms,
                 double max_accel_ms,
                 double max_steering_rad,
                 double min_steering_rad,
                 double max_steering_rate_rad,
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
                 double grid_side_range,
                 double vehicle_width,
                 double vehicle_length,
                 double obstacle_safety_distance):
        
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

    cdef double normalize_angle(self, double angle):
        """Normalize angle to [-pi, pi]"""
        while angle > M_PI:
            angle -= 2.0 * M_PI
        while angle < -M_PI:
            angle += 2.0 * M_PI
        return angle

    cdef void motion(self, double[5] x, double v, double delta, double dt):
        """Bicycle model motion equations
        x: [x, y, yaw, v, delta]
        """
        # Update state
        x[0] += x[3] * cos(x[2]) * dt
        x[1] += x[3] * sin(x[2]) * dt
        x[2] += x[3] * tan(delta) / self.wheelbase * dt
        x[3] = v  # Set velocity directly
        x[4] = delta  # Set steering directly
        
        # Normalize angle
        x[2] = self.normalize_angle(x[2])

    cdef np.ndarray[DTYPE_t, ndim=2] calc_trajectory(self, double[5] x_init, double v, double delta):
        """Calculate trajectory given initial state and controls"""
        cdef:
            double[5] x
            double time = 0.0
            int steps = int(self.predict_time / self.dt) + 1
            np.ndarray[DTYPE_t, ndim=2] trajectory = np.zeros((steps, 5), dtype=np.float64)
            int i
        
        # Initialize state
        for i in range(5):
            x[i] = x_init[i]
        
        # First point
        for i in range(5):
            trajectory[0, i] = x[i]
        
        # Simulate motion
        i = 1
        while time < self.predict_time:
            self.motion(x, v, delta, self.dt)
            for j in range(5):
                trajectory[i, j] = x[j]
            time += self.dt
            i += 1
            if i >= steps:
                break
        
        return trajectory[:i]

    cdef double calc_to_goal_cost(self, np.ndarray[DTYPE_t, ndim=2] trajectory, double[2] goal):
        """Calculate heading cost"""
        cdef:
            double traj_heading = trajectory[-1, 2]
            double goal_heading
            double angle_diff

        goal_heading = atan2(goal[1] - trajectory[-1, 1], goal[0] - trajectory[-1, 0])
        angle_diff = fabs(self.normalize_angle(traj_heading - goal_heading))
        
        # Normalize to 0~1 range
        return angle_diff / M_PI

    cdef double calc_speed_cost(self, double v):
        """Calculate speed cost"""
        # Lower cost for higher speed
        return 1.0 - (v / self.max_speed_ms)

    cdef double calc_obstacle_cost(self, np.ndarray[DTYPE_t, ndim=2] trajectory, np.ndarray[DTYPE_t, ndim=2] obstacles):
        """Calculate obstacle cost"""
        cdef:
            int traj_len = trajectory.shape[0]
            int obs_len = obstacles.shape[0]
            int i, j
            double min_dist = INFINITY
            double dx, dy, dist
            double safety_radius = self.obstacle_safety_distance + self.vehicle_width / 2.0
        
        # If no obstacles, return zero cost
        if obs_len == 0:
            return 0.0
            
        # Check each trajectory point against obstacles
        for i in range(traj_len):
            for j in range(obs_len):
                dx = trajectory[i, 0] - obstacles[j, 0]
                dy = trajectory[i, 1] - obstacles[j, 1]
                dist = sqrt(dx*dx + dy*dy)
                
                if dist < min_dist:
                    min_dist = dist
        
        # If collision detected
        if min_dist <= safety_radius:
            return INFINITY
        
        # Exponential cost based on distance
        if min_dist < safety_radius * 2.0:
            return exp(safety_radius * 2.0 - min_dist)
        
        return 0.0

    def calc_control_and_trajectory(self, 
                                   np.ndarray[DTYPE_t, ndim=1] x_init,
                                   double current_v, 
                                   double current_delta,
                                   np.ndarray[DTYPE_t, ndim=1] goal_point,
                                   np.ndarray[DTYPE_t, ndim=2] obstacles):
        """Calculate optimal control input and trajectory"""
        cdef:
            double[5] x = [x_init[0], x_init[1], x_init[2], current_v, current_delta]
            double[2] goal = [goal_point[0], goal_point[1]]
            double v_min, v_max, delta_min, delta_max
            double v_delta, delta_delta
            double v, delta
            double min_cost = INFINITY
            double to_goal_cost, speed_cost, obstacle_cost, total_cost
            double best_v = 0.0
            double best_delta = 0.0
            np.ndarray[DTYPE_t, ndim=2] trajectory, best_trajectory
            list all_trajectories = []
        
        # Calculate dynamic window
        v_delta = self.max_accel_ms * self.dt
        v_min = max(self.min_speed_ms, current_v - v_delta)
        v_max = min(self.max_speed_ms, current_v + v_delta)
        
        delta_delta = self.max_steering_rate_rad * self.dt
        delta_min = max(self.min_steering_rad, current_delta - delta_delta)
        delta_max = min(self.max_steering_rad, current_delta + delta_delta)
        
        # Velocity sampling
        cdef double v_step = (v_max - v_min) / max(1, self.num_speed_sample - 1)
        
        # Steering sampling
        cdef double delta_step = (delta_max - delta_min) / max(1, self.num_steering_sample - 1)
        
        for i in range(self.num_speed_sample):
            v = v_min + i * v_step
            
            for j in range(self.num_steering_sample):
                delta = delta_min + j * delta_step
                
                # Calculate trajectory
                trajectory = self.calc_trajectory(x, v, delta)
                
                # Save trajectory for visualization
                all_trajectories.append(trajectory)
                
                # Skip if trajectory is empty
                if trajectory.shape[0] <= 1:
                    continue
                
                # Calculate costs
                to_goal_cost = self.calc_to_goal_cost(trajectory, goal)
                speed_cost = self.calc_speed_cost(v)
                obstacle_cost = self.calc_obstacle_cost(trajectory, obstacles)
                
                # Skip if collision detected
                if obstacle_cost == INFINITY:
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
        if min_cost == INFINITY:
            best_v = 0.0
            best_delta = 0.0
            best_trajectory = self.calc_trajectory(x, best_v, best_delta)
        
        return best_v, best_delta, best_trajectory, all_trajectories 