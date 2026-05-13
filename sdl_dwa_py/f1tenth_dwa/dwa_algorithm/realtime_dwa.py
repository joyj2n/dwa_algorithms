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
Highly optimized Real-time DWA Algorithm for F1TENTH with Jetson Orin Nano.
This implementation is optimized for performance on ARM architecture.
"""

import numpy as np
import time
import threading
import traceback
from numba import njit, prange

# 상대 경로 대신 절대 경로 사용 (모듈을 직접 실행할 때)
try:
    from .bitmap_collision import BitmapCollisionChecker
except ImportError:
    # 직접 실행 시 절대 경로 사용
    from bitmap_collision import BitmapCollisionChecker

# ------------------------------------------------------------------------------
# Numba accelerated core functions for trajectory calculation
# ------------------------------------------------------------------------------

@njit(cache=True)
def motion(x, u, dt=0.1):
    """
    Motion model: Calculate next state from current state and control input
    
    Args:
        x: Current state [x, y, yaw, v]
        u: Control input [v, yaw_rate]
        dt: Time step
        
    Returns:
        x_new: New state [x, y, yaw, v]
    """
    # State update
    x[0] += x[3] * np.cos(x[2]) * dt
    x[1] += x[3] * np.sin(x[2]) * dt
    x[2] += u[1] * dt
    x[3] = u[0]
    
    return x

@njit(cache=True)
def generate_trajectory(x_init, v, y, dt=0.1, predict_time=3.0):
    """
    Generate trajectory from initial state with constant controls
    
    Args:
        x_init: Initial state [x, y, yaw, v]
        v: Target velocity
        y: Target yaw rate
        dt: Time step
        predict_time: Prediction horizon
        
    Returns:
        trajectory: Array of states
    """
    # Copy initial state to avoid modifying it
    x = x_init.copy()
    
    # Calculate number of steps
    n_steps = max(3, round(predict_time / dt))
    
    # Initialize trajectory
    trajectory = np.zeros((n_steps, 4))
    trajectory[0] = x
    
    # Generate trajectory
    for i in range(1, n_steps):
        x = motion(x.copy(), [v, y], dt)
        trajectory[i] = x
    
    return trajectory

@njit(cache=True, parallel=True)
def generate_trajectory_candidates(x, dv_set, dy_set, dt, predict_time=3.0):
    """
    Generate all candidate trajectories in parallel
    
    Args:
        x: Current state [x, y, yaw, v]
        dv_set: Set of velocity samples
        dy_set: Set of yaw rate samples
        dt: Time step
        predict_time: Prediction horizon
        
    Returns:
        all_trajectories: Array of all trajectories
    """
    # Calculate number of trajectories
    n_v = len(dv_set)
    n_y = len(dy_set)
    n_trajectories = n_v * n_y
    
    # Calculate number of steps for each trajectory
    n_steps = max(3, round(predict_time / dt))
    
    # Initialize array for all trajectories
    all_trajectories = np.zeros((n_trajectories, n_steps, 4))
    
    # Generate all trajectories in parallel
    idx = 0
    for i in prange(n_v):
        for j in range(n_y):
            # Calculate new controls
            v = dv_set[i]
            y = dy_set[j]
            
            # Generate trajectory
            traj = generate_trajectory(x, v, y, dt, predict_time)
            
            # Store trajectory
            all_trajectories[idx] = traj
            idx += 1
    
    return all_trajectories

@njit(cache=True)
def calc_dynamic_window(x, v_min, v_max, y_min, y_max, v_resolution, yaw_resolution):
    """
    Calculate dynamic window based on current state and vehicle constraints
    
    Args:
        x: Current state [x, y, yaw, v]
        v_min: Minimum velocity
        v_max: Maximum velocity
        y_min: Minimum yaw rate
        y_max: Maximum yaw rate
        v_resolution: Velocity resolution
        yaw_resolution: Yaw rate resolution
        
    Returns:
        dv: Velocity samples in dynamic window
        dy: Yaw rate samples in dynamic window
    """
    # Current velocity
    v_current = x[3]
    
    # Fast adaptive sampling: fewer samples when going straight, more when turning
    # Create samples with explicit float32 dtype
    v_range = int((v_max - v_min) / v_resolution) + 1
    y_range = int((y_max - y_min) / yaw_resolution) + 1
    
    # Create arrays with explicit float32 dtype
    dv = np.zeros(v_range, dtype=np.float32)
    dy = np.zeros(y_range, dtype=np.float32)
    
    # Fill arrays manually to ensure dtype consistency
    for i in range(v_range):
        dv[i] = v_min + i * v_resolution
    
    for i in range(y_range):
        dy[i] = y_min + i * yaw_resolution
    
    # Optimize: reduce samples when not needed
    # If current velocity is already high and we're going straight, reduce velocity samples
    if v_current > 0.7 * v_max and abs(x[2]) < 0.1:
        # Bias towards maintaining current speed
        dv = np.array([v_current * 0.9, v_current, v_current * 1.1], dtype=np.float32)
        # Clip values to ensure they're within range
        for i in range(len(dv)):
            if dv[i] < v_min:
                dv[i] = v_min
            if dv[i] > v_max:
                dv[i] = v_max
    
    return dv, dy

@njit(cache=True)
def calc_control_and_trajectory(x, dv_set, dy_set, goal, collision_results, 
                               to_goal_cost_gain, speed_cost_gain, yaw_cost_gain,
                               max_speed, dt, predict_time=3.0):
    """
    Calculate best control input and corresponding trajectory
    
    Args:
        x: Current state [x, y, yaw, v]
        dv_set: Set of velocity samples
        dy_set: Set of yaw rate samples 
        goal: Goal position [x, y]
        collision_results: Collision results from collision checker
        to_goal_cost_gain: Goal cost gain
        speed_cost_gain: Speed cost gain
        yaw_cost_gain: Yaw rate cost gain
        max_speed: Maximum speed
        dt: Time step
        predict_time: Prediction horizon
        
    Returns:
        best_u: Best control input [v, yaw_rate]
        best_trajectory: Best trajectory
    """
    # Initialize best controls and costs
    best_cost = float('inf')
    best_u = [0.0, 0.0]
    best_trajectory = None
    
    # Total number of trajectories
    n_v = len(dv_set)
    n_y = len(dy_set)
    n_trajectories = n_v * n_y
    
    # Calculate trajectory scores
    for i in range(n_trajectories):
        # Get trajectory index
        v_idx = i // n_y
        y_idx = i % n_y
        
        # Get trajectory controls
        v = dv_set[v_idx]
        y = dy_set[y_idx]
        
        # Skip if collision detected
        if collision_results[i, 1] > 0.5:  # Collision flag is in second column
            continue
        
        # Generate trajectory (this is quick since we only need final position)
        traj = generate_trajectory(x, v, y, dt, predict_time)
        
        # Calculate costs
        goal_cost = to_goal_cost_gain * np.hypot(traj[-1, 0] - goal[0], traj[-1, 1] - goal[1])
        speed_cost = speed_cost_gain * (max_speed - traj[-1, 3])
        yaw_cost = yaw_cost_gain * abs(y)
        
        # Total cost
        total_cost = goal_cost + speed_cost + yaw_cost
        
        # Update best
        if total_cost < best_cost:
            best_cost = total_cost
            best_u = [v, y]
            best_trajectory = traj
    
    # Check if no valid trajectory
    if best_trajectory is None:
        # Emergency stop - slow down and go straight
        best_u = [x[3] * 0.5, 0.0]
        best_trajectory = generate_trajectory(x, best_u[0], best_u[1], dt, predict_time)
    
    return best_u, best_trajectory


# ------------------------------------------------------------------------------
# Real-time DWA controller with performance monitoring
# ------------------------------------------------------------------------------

class F1TENTHRealtimeDWA:
    """
    Highly optimized real-time DWA controller for F1TENTH with Jetson Orin Nano
    """
    def __init__(self, config=None):
        """
        Initialize real-time DWA controller
        
        Args:
            config: Configuration dictionary
        """
        # Default configuration
        self.config = {
            'max_speed': 3.0,          # [m/s]
            'min_speed': 0.0,          # [m/s]
            'max_accel': 2.0,          # [m/s^2]
            'max_yawrate': 1.5,        # [rad/s]
            'max_dyawrate': 3.0,       # [rad/s^2]
            'v_resolution': 0.1,       # [m/s]
            'yawrate_resolution': 0.1, # [rad/s]
            'dt': 0.1,                 # [s]
            'predict_time': 2.0,       # [s]
            'to_goal_cost_gain': 1.0,
            'speed_cost_gain': 1.0,
            'yaw_cost_gain': 1.0,
            'collision_check_quality': 0,  # 0: low, 1: medium, 2: high
        }
        
        # Update config with provided values
        if config is not None:
            for key in config:
                if key in self.config:
                    self.config[key] = config[key]
        
        # Initialize collision checker
        self.collision_checker = BitmapCollisionChecker(grid_size=0.05, width=400, height=400)
        
        # Initialize state
        self.x = np.array([0.0, 0.0, 0.0, 0.0])  # Initial state
        self.last_u = [0.0, 0.0]  # Last control input
        self.goal = np.array([0.0, 0.0])  # Current goal
        
        # Performance tracking
        self.calculation_times = []  # Calculation times
        self.last_calc_time = 0
        
        # Threading for async calculation
        self.lock = threading.Lock()
        self.thread_lock = threading.Lock()
        self.calculation_thread = None
        self.is_calculating = False
        
        # Flags
        self.initialized = False
        self.has_goal = False
        self.emergency = False
        
        # Precomputed windows
        self.current_dv = np.array([0.0])
        self.current_dy = np.array([0.0])
        
        # Computation metrics
        self.last_total_time = 0
        self.last_collision_time = 0
        self.last_trajectory_time = 0
        self.last_control_time = 0
        
        # Smooth control variables
        self.smooth_v = 0.0
        self.smooth_y = 0.0
        self.alpha = 0.7  # Smoothing factor
    
    def set_goal(self, goal):
        """
        Set goal position
        
        Args:
            goal: Goal position [x, y]
        """
        with self.lock:
            self.goal = np.array(goal)
            self.has_goal = True
    
    def update_state(self, x):
        """
        Update current state
        
        Args:
            x: Current state [x, y, yaw, v]
        """
        with self.lock:
            self.x = np.array(x)
            self.initialized = True
    
    def update_config(self, config):
        """
        Update configuration
        
        Args:
            config: Configuration dictionary
        """
        with self.lock:
            for key in config:
                if key in self.config:
                    self.config[key] = config[key]
    
    def update_from_laserscan(self, scan, angle_min, angle_increment):
        """
        Update collision checker from laser scan
        
        Args:
            scan: LaserScan ranges
            angle_min: Start angle of scan
            angle_increment: Angle between scan points
        """
        # Pass through to collision checker
        update_time = self.collision_checker.update_from_laserscan(
            scan, angle_min, angle_increment)
        
        # Check if update was successful
        if update_time >= 999.0:
            # Error occurred, mark emergency
            self.emergency = True
        else:
            self.emergency = False
    
    def _calculate_control_async(self):
        """
        Calculate control input asynchronously
        """
        try:
            # Set calculating flag
            self.is_calculating = True
            
            # Start timer
            start_total = time.time()
            
            # Copy state and goal to avoid race condition
            with self.lock:
                if not self.initialized or not self.has_goal:
                    self.is_calculating = False
                    return
                
                x = self.x.copy()
                goal = self.goal.copy()
                config = self.config.copy()
            
            # Check if goal is already reached (within threshold)
            dist_to_goal = np.hypot(x[0] - goal[0], x[1] - goal[1])
            if dist_to_goal < 0.3:  # 30cm threshold
                # Goal reached, stop
                with self.lock:
                    self.last_u = [0.0, 0.0]
                    self.smooth_v = 0.0
                    self.smooth_y = 0.0
                    self.is_calculating = False
                return
            
            # Calculate dynamic window
            calc_window_start = time.time()
            dv, dy = calc_dynamic_window(x, self.config['min_speed'], self.config['max_speed'],
                                        -self.config['max_yawrate'], self.config['max_yawrate'],
                                        self.config['v_resolution'], self.config['yawrate_resolution'])
            self.current_dv = dv
            self.current_dy = dy
            
            # Generate trajectory candidates
            calc_traj_start = time.time()
            predict_time = min(2.0, max(0.5, dist_to_goal / max(0.5, x[3])))
            trajectories = generate_trajectory_candidates(x, dv, dy, self.config['dt'], predict_time)
            
            # Reshape trajectories for collision checking
            traj_collision_time = time.time()
            
            # Check collisions in batch
            collision_results, collision_time = self.collision_checker.check_trajectories_batch(trajectories)
            
            # Calculate best control input and trajectory
            calc_control_start = time.time()
            best_u, best_trajectory = calc_control_and_trajectory(
                x, dv, dy, goal, collision_results,
                self.config['to_goal_cost_gain'], self.config['speed_cost_gain'], self.config['yaw_cost_gain'],
                self.config['max_speed'], self.config['dt'], predict_time)
            
            # Emergency handling
            if self.emergency:
                # Emergency - reduced speed
                best_u[0] = min(0.5, best_u[0])
            
            # Control smoothing to prevent jerks
            with self.lock:
                # Apply smoothing to avoid jerky motion
                if abs(self.smooth_v) < 0.001:  # First time or after stop
                    self.smooth_v = best_u[0]
                    self.smooth_y = best_u[1]
                else:
                    self.smooth_v = self.alpha * self.smooth_v + (1 - self.alpha) * best_u[0]
                    self.smooth_y = self.alpha * self.smooth_y + (1 - self.alpha) * best_u[1]
                
                # Store smoothed controls as last controls
                self.last_u = [self.smooth_v, self.smooth_y]
                
                # Store timing information
                total_time = time.time() - start_total
                self.last_calc_time = total_time
                self.calculation_times.append(total_time)
                if len(self.calculation_times) > 20:
                    self.calculation_times.pop(0)
                
                # Store detailed timing
                self.last_total_time = total_time
                self.last_trajectory_time = traj_collision_time - calc_traj_start
                self.last_collision_time = calc_control_start - traj_collision_time
                self.last_control_time = time.time() - calc_control_start
        
        except Exception as e:
            print(f"Error in DWA calculation: {e}")
            traceback.print_exc()
            
            # Emergency stop
            with self.lock:
                # Slow down 
                self.last_u = [min(self.x[3] * 0.5, 0.5), 0.0]
                self.smooth_v = self.last_u[0]
                self.smooth_y = 0.0
        
        finally:
            # Clear calculating flag
            self.is_calculating = False
    
    def calculate_control(self):
        """
        Calculate control input in a separate thread to avoid blocking
        
        Returns:
            True if calculation started, False otherwise
        """
        with self.thread_lock:
            # Check if already calculating
            if self.is_calculating:
                return False
            
            # Check if initialized and has goal
            if not self.initialized or not self.has_goal:
                return False
            
            # Check if collision checker is initialized
            if not self.collision_checker.initialized:
                return False
            
            # Start calculation thread
            self.calculation_thread = threading.Thread(target=self._calculate_control_async)
            self.calculation_thread.daemon = True
            self.calculation_thread.start()
            
            return True
    
    def get_control(self):
        """
        Get latest control input
        
        Returns:
            [v, yaw_rate]: Control input
        """
        with self.lock:
            return self.last_u
    
    def get_performance_stats(self):
        """
        Get performance statistics
        
        Returns:
            stats: Performance statistics
        """
        with self.lock:
            stats = {
                "dwa_total_avg_ms": 1000 * np.mean(self.calculation_times) if self.calculation_times else 0,
                "dwa_count": len(self.calculation_times),
                "last_calc_time_ms": 1000 * self.last_calc_time,
                "last_total_time_ms": 1000 * self.last_total_time,
                "last_trajectory_time_ms": 1000 * self.last_trajectory_time,
                "last_collision_time_ms": 1000 * self.last_collision_time,
                "last_control_time_ms": 1000 * self.last_control_time,
                "emergency": self.emergency,
                "collision_stats": self.collision_checker.get_performance_stats()
            }
            return stats

# ------------------------------------------------------------------------------
# Main function for testing
# ------------------------------------------------------------------------------

def test_realtime_dwa():
    """Test the real-time DWA controller"""
    # Create DWA controller
    config = {
        'max_speed': 2.0,
        'min_speed': 0.0,
        'max_accel': 1.0,
        'max_yawrate': 1.0,
        'dt': 0.1,
        'predict_time': 1.5,
    }
    dwa = F1TENTHRealtimeDWA(config)
    
    # Set initial state
    x = [0.0, 0.0, 0.0, 0.0]  # [x, y, yaw, v]
    dwa.update_state(x)
    
    # Set goal
    goal = [5.0, 5.0]
    dwa.set_goal(goal)
    
    # Simulate laser scan
    scan_size = 720
    scan = np.ones(scan_size) * 10.0  # 10m range
    
    # Add some obstacles
    scan[300:320] = 1.0  # Obstacle at 1m
    scan[400:420] = 2.0  # Obstacle at 2m
    
    angle_min = -np.pi
    angle_increment = 2 * np.pi / scan_size
    
    # Update collision checker
    dwa.update_from_laserscan(scan, angle_min, angle_increment)
    
    # Calculate control
    dwa.calculate_control()
    
    # Wait for calculation to complete
    time.sleep(0.5)
    
    # Get control
    u = dwa.get_control()
    print(f"Control: v={u[0]:.2f} m/s, yaw_rate={u[1]:.2f} rad/s")
    
    # Get performance stats
    stats = dwa.get_performance_stats()
    print(f"Performance stats: {stats}")


if __name__ == "__main__":
    test_realtime_dwa() 