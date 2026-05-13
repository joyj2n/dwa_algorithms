#!/usr/bin python3

# Copyright (c) 2025 System Dynamics Lab (SDL) at Pusan National University
# , South Korea (PNU)
# SDL Homepage, see <https://sites.google.com/view/sysdyn/home?authuser=0>
#
# This work is licensed under the terms of the MIT license.
# For a copy, see <https://opensource.org/licenses/MIT>.
# 
# Professor : Seunghun Baek
# Authors   : Jaewoon Lee (M.S student at SDL), email: jaewoon99@pusan.ac.kr
#             Huijin Jo   (M.S student at SDL), email: dydwls7977@pusan.ac.kr

import numpy as np
from scipy.spatial import cKDTree

class DWAController:
    def __init__(self, look_ahead_point: int,
                 max_speed_ms: float,
                 min_speed_ms: float,
                 max_accel_ms: float,
                 max_steering_rad: float,
                 min_steering_rad: float,
                 max_steering_rate_rad: float,
                 wheelbase: float,
                 num_speed_sample: int,
                 num_steering_sample: int,
                 predict_time: float,
                 dt: float,
                 weight_to_goal:float,
                 weight_speed: float,
                 weight_obstacle: float,
                 steer_window_rad: float,
                 velocity_window_ms: float,
                 grid_size: float,
                 grid_forward_range: float,
                 grid_backward_range: float,
                 grid_side_range: float):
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
        self.current_x = None
        self.current_y = None
        self.current_yaw = None
        self.current_v = None
        self.current_steering = None
        self.global_path = None
        self.closest_wp_idx = None
        self.obstacles = None
        self.grid = None
        self.lookahead_marker = None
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

# ------------------------------------------------------------------------------------------------------------------------
# TODO LIST
# ------------------------------------------------------------------------------------------------------------------------
# 1. complete the bicycle model equation
# 2. complete the dynamic window calculation
# 3. complete the heading cost calculation
# 4. complete the obstacle cost calculation
# 5. complete the speed cost calculation
# ------------------------------------------------------------------------------------------------------------------------
# ↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓↓
# ------------------------------------------------------------------------------------------------------------------------

    def motion(self, x: list, u: list, dt: float) -> list:
        """
        vehicle motion model simulation (bicycle model)
        x: [x(m), y(m), yaw(rad), v(m/s)]
        u: [a(m/s²), delta(rad)]
        """
        # TODO 1: complete the bicycle model equation
        # hint: x[0] is x coordinate, x[1] is y coordinate, x[2] is yaw angle, x[3] is velocity
        # hint: u[0] is acceleration, u[1] is steering angle, self.wheelbase
        # bicycle model equation
        x[0] += x[3]*np.cos(x[2])*dt
        x[1] += x[3]*np.sin(x[2])*dt
        x[2] += x[3]*np.tan(u[1])/self.wheelbase*dt
        x[3] += u[0]*dt
        
        # speed limit
        x[3] = max(min(x[3], self.max_speed_ms), self.min_speed_ms)
        
        # normalize yaw angle
        x[2] = self.normalize_angle(x[2])
        
        return x

    def calc_dynamic_window(self, x: list, v_current: float, delta_current: float) -> list:
        """
        calculate possible speed and steering angle range considering dynamic constraints and current state
        """
        # TODO 2: complete the dynamic window calculation
        # hint: use self.min_speed_ms, self.max_speed_ms, self.min_steering_rad, self.max_steering_rad, self.max_accel_ms, self.max_steering_rate_rad, self.predict_time
        # hint: consider max_accel_ms and max_steering_rate_rad
        # hint: use self.predict_time

        # speed range
        v_min = self.min_speed_ms
        v_max = self.max_speed_ms
        v_delta = self.max_accel_ms*self.predict_time
        v_lower = max(v_min, v_current-v_delta)
        v_upper = min(v_max, v_current+v_delta)
        
        # steering angle limit
        delta_min = self.min_steering_rad
        delta_max = self.max_steering_rad
        
        # steering rate limit
        d_delta = self.max_steering_rate_rad*self.predict_time
        delta_lower = max(delta_min, delta_current-d_delta)
        delta_upper = min(delta_max, delta_current+d_delta)
        
        return [v_lower, v_upper, delta_lower, delta_upper]
    
    def calc_to_goal_cost(self, trajectory: list, goal: list) -> float:
        """calculate heading cost"""
        # TODO 3: complete the heading cost calculation
        # hint: trajectory[index, :] = [x, y, yaw, v]
        # hint: use np.arctan2
        traj_heading = trajectory[-1, 2]
        goal_heading = np.arctan2(goal[1]-trajectory[-1,1],
                                  goal[0]-trajectory[-1,0])

        angle_diff = abs(self.normalize_angle(traj_heading - goal_heading))
        
        # normalize to 0~1 range
        return angle_diff / np.pi
    
    def calc_obstacle_cost(self, trajectory: list, obstacles: list) -> float:
        """check obstacle around trajectory and calculate cost"""
        # TODO 4: complete the obstacle cost calculation
        if obstacles is None or len(obstacles) == 0:
            return 0.0
        
        # hint: self.check_collision returns True if collision is detected
        if self.check_collision(trajectory, obstacles):
            return float('inf')
        
        # if no collision, calculate obstacle cost based on distance
        SAFETY_RADIUS = 3.0  # safety radius (m)
        VEHICLE_WIDTH = 2.0  # vehicle width (m)

        obstacles_array = np.array(obstacles)
        obstacle_tree = cKDTree(obstacles_array)

        traj_points = trajectory[:, 0:2]

        distances, _ = obstacle_tree.query(traj_points, k=1)
        
        min_dist = np.min(distances)

        if min_dist < SAFETY_RADIUS + VEHICLE_WIDTH/2:
            return np.exp(SAFETY_RADIUS - min_dist)
        return 0.0

    def calc_speed_cost(self, v: float) -> float:
        """calculate speed cost"""
        # TODO 5: complete the speed cost calculation
        # hint: speed cost is lower when speed is closer to max speed
        # hint: return cost in range 0~1
        return 1.0-(v/self.max_speed_ms)

    def calc_trajectory(self, x_init: list, v: float, delta: float, predict_time: float) -> list:
        """
        predict trajectory with given speed and steering angle
        """
        x = np.array(x_init)
        trajectory = np.array([x])
        time = 0
        
        while time <= predict_time:
            # input acceleration and steering angle
            control_input = [0.0, delta]
            
            # assign v to x[3] only at first step
            if time == 0:
                x[3] = v

            x = self.motion(x, control_input, self.dt)
            trajectory = np.vstack((trajectory, x))
            time += self.dt
        
        return trajectory

    def calc_control_and_trajectory_with_candidates(self, x: list, dw: list, target_idx: int, obstacles: list) -> tuple:
        """
        calculate optimal control input and trajectory + return all candidate trajectories
        """
        x_init = np.array(x)
        min_cost = float('inf')
        best_u = [0.0, 0.0]
        cost_components = [0.0, 0.0, 0.0]  # [to_goal, speed, obstacle]
        best_trajectory = np.array([x_init])
        all_trajectories = []

        # dynamic window
        v_min = dw[0]
        v_max = dw[1]
        delta_min = dw[2]
        delta_max = dw[3]
        
        # speed sampling
        v_samples = np.linspace(v_min, v_max, self.num_speed_sample)
        
        # steering angle sampling
        delta_samples = np.linspace(delta_min, delta_max, self.num_steering_sample)
        
        obstacle_distance_map = None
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
        
        all_trajectories_with_params = []
        
        for v in v_samples:
            for delta in delta_samples:
                # calculate trajectory
                trajectory = self.calc_trajectory(x_init, v, delta, self.predict_time)
                
                # save candidate trajectory with parameters
                all_trajectories_with_params.append((trajectory, v, delta))
                all_trajectories.append(trajectory)
        
        for i, (trajectory, v, delta) in enumerate(all_trajectories_with_params):
            # heading to goal cost
            to_goal_cost = self.calc_to_goal_cost(trajectory, self.global_path[target_idx])
            
            # speed cost
            speed_cost = self.calc_speed_cost(v)
            
            # obstacle cost
            if self.obstacle_grid is not None:
                ob_cost = self.calc_obstacle_cost_from_grid(trajectory)
            else:
                # existing method or pre-calculated map
                if obstacle_distance_map is not None:
                    ob_cost = self.calc_obstacle_cost_from_map(trajectory, obstacle_distance_map)
                else:
                    ob_cost = self.calc_obstacle_cost(trajectory, obstacles)
            # TODO 6: complete the total cost calculation
            # hint: use self.weight_to_goal, self.weight_speed, self.weight_obstacle
            # total cost
            final_cost = (self.weight_to_goal * to_goal_cost + 
                         self.weight_speed * speed_cost + 
                         self.weight_obstacle * ob_cost)
            
            # handle NaN or inf cost
            if np.isnan(final_cost) or np.isinf(final_cost):
                continue
            
            # update best trajectory
            if min_cost > final_cost:
                min_cost = final_cost
                best_u = [v, delta]
                best_trajectory = trajectory
                cost_components = [self.weight_to_goal * to_goal_cost, self.weight_speed * speed_cost, self.weight_obstacle * ob_cost]
        
        # if no valid path, use safe default value
        if min_cost == float('inf'):
            best_u = [max(self.min_speed_ms, self.current_v * 0.8), self.current_steering]
            best_trajectory = self.calc_trajectory(x_init, best_u[0], best_u[1], self.predict_time)
            cost_components = [float('inf'), 0, 0]
            
        return best_u, best_trajectory, all_trajectories, cost_components

    
# ------------------------------------------------------------------------------------------------------------------------
# ↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑↑
# ------------------------------------------------------------------------------------------------------------------------

    
    def normalize_angle(self, angle: float) -> float:
        """
        normalize angle to -pi and pi
        """
        while angle > np.pi:
            angle -= 2.0 * np.pi
        while angle < -np.pi:
            angle += 2.0 * np.pi
        return angle

    def update(self, current_pose: list, current_yaw: float, current_v: float, current_steering: float, global_path: list, closest_wp_idx: int, obstacles: list, obstacle_grid=None):
        """
        update controller state
        """
        self.current_x = current_pose[0]
        self.current_y = current_pose[1]
        self.current_yaw = self.normalize_angle(current_yaw)
        self.current_v = current_v
        self.current_steering = self.normalize_angle(current_steering)
        self.global_path = global_path
        self.closest_wp_idx = closest_wp_idx
        self.obstacles = obstacles
        self.obstacle_grid = obstacle_grid

    def run_step_with_trajectories(self) -> tuple:
        """
        return control command and optimal trajectory + all candidate trajectories
        """
        if self.global_path is None or self.closest_wp_idx is None:
            return 0.0, 0.0, None, [], [float('inf'), 0, 0, 0]  # if no path, return stop + empty trajectory
        
        x = [self.current_x, self.current_y, self.current_yaw, self.current_v]
        
        # set target point
        target_idx = min(self.closest_wp_idx + self.look_ahead_point, len(self.global_path) - 1)
        
        # calculate dynamic window - based on current state
        self.current_steering = self.normalize_angle(self.current_steering)
        dw = self.calc_dynamic_window(x, self.current_v, self.current_steering)
        
        # calculate optimal control input and trajectory + save all candidate trajectories
        u, best_trajectory, all_trajectories, cost = self.calc_control_and_trajectory_with_candidates(x=x,
                                                                                                      dw=dw,
                                                                                                      target_idx=target_idx,
                                                                                                      obstacles=self.obstacles)
        
        # return target speed and steering angle
        v_target = u[0]  # target speed 
        delta = u[1]     # target steering angle (rad)
        
        # safety limit
        v_target = max(min(v_target, self.max_speed_ms), self.min_speed_ms)
        delta = max(min(delta, self.max_steering_rad), self.min_steering_rad)
        delta = self.normalize_angle(delta)
        
        return v_target, delta, best_trajectory, all_trajectories, cost

    def local_to_global(self, points_local: list) -> list:
        """convert local coordinates to global coordinates"""
        if not isinstance(points_local, np.ndarray):
            points_local = np.array(points_local)
        
        cos_yaw = np.cos(self.current_yaw)
        sin_yaw = np.sin(self.current_yaw)

        points_global = points_local * cos_yaw - points_local * sin_yaw + self.current_x
        points_global[:, 1] = points_local[:, 0] * sin_yaw + points_local[:, 1] * cos_yaw + self.current_y
        
        return points_global
    
    
    def global_to_local(self, points_global: list) -> list:
        """convert global coordinates to local coordinates"""
        if not isinstance(points_global, np.ndarray):
            points_global = np.array(points_global)

        dx = points_global[:, 0] - self.current_x
        dy = points_global[:, 1] - self.current_y

        cos_yaw = np.cos(-self.current_yaw)
        sin_yaw = np.sin(-self.current_yaw)
        
        points_local = np.zeros_like(points_global)
        points_local[:, 0] = dx * cos_yaw - dy * sin_yaw
        points_local[:, 1] = dx * sin_yaw + dy * cos_yaw
        
        return points_local
    
    def calc_obstacle_cost_from_grid(self, trajectory: list) -> float:
        """calculate obstacle cost using grid map"""
        if self.obstacle_grid is None:
            return 0.0
        
        SAFETY_RADIUS = 2.5      # safety radius (m)
        VEHICLE_WIDTH = 2.0      # vehicle width (m)
        
        # grid parameters (set in dwa_controller_v2.py)
        grid = self.obstacle_grid
        grid_size = 0.3  # grid size (m)
        grid_forward_range = 20.0
        grid_backward_range = 5.0
        grid_side_range = 12.5
        
        # grid dimensions
        grid_dim_x = int((grid_forward_range + grid_backward_range) / grid_size)
        grid_dim_y = int(grid_side_range * 2 / grid_size)
        
        vehicle_grid_x = int(grid_backward_range / grid_size)  
        vehicle_grid_y = grid_dim_y // 2

        traj_points = trajectory[:, 0:2]  # extract x, y coordinates only
        traj_points_local = self.global_to_local(traj_points)

        traj_grid_x = np.round((traj_points_local[:, 0] + grid_backward_range) / grid_size).astype(int)
        traj_grid_y = np.round((traj_points_local[:, 1] + grid_side_range) / grid_size).astype(int)
        
        # check grid range and clip
        valid_idx = (0 <= traj_grid_x) & (traj_grid_x < grid_dim_x) & (0 <= traj_grid_y) & (traj_grid_y < grid_dim_y)

        if not np.any(valid_idx):
            return float('inf')
        
        valid_x = traj_grid_x[valid_idx]
        valid_y = traj_grid_y[valid_idx]
        
        if np.any(grid[valid_y, valid_x] == 1):
            return float('inf')
        
        # calculate minimum distance to obstacle using KDTree
        obstacle_points = np.argwhere(grid == 1)
        
        if len(obstacle_points) == 0:
            return 0.0
        
        obstacle_points = np.fliplr(obstacle_points)

        obstacle_local_x = (obstacle_points[:, 0] - vehicle_grid_x) * grid_size
        obstacle_local_y = (obstacle_points[:, 1] - vehicle_grid_y) * grid_size
        obstacle_local = np.column_stack((obstacle_local_x, obstacle_local_y))
        
        obstacle_tree = cKDTree(obstacle_local)

        valid_traj_local = traj_points_local[valid_idx]
        distances, _ = obstacle_tree.query(valid_traj_local, k=1)

        safety_mask = distances < SAFETY_RADIUS + VEHICLE_WIDTH/2
        if np.any(safety_mask):
            min_safety_dist = np.min(distances[safety_mask])
            return np.exp(SAFETY_RADIUS - min_safety_dist)

        return 0.0
    
    def calc_obstacle_cost_from_map(self, trajectory: list, obstacle_distance_map: dict) -> float:
        """calculate obstacle cost using pre-calculated distance map"""
        SAFETY_RADIUS = 2.5      # safety radius (m)
        CRITICAL_RADIUS = 0.7    # critical radius (m)
        VEHICLE_WIDTH = 2.0      # vehicle width (m)
        
        # trajectory coordinates
        traj_points = trajectory[:, 0:2]  # extract x, y coordinates only
        
        # KDTree for nearest distance calculation
        grid_tree = cKDTree(obstacle_distance_map['points'])
        
        _, indices = grid_tree.query(traj_points)
        
        distances = obstacle_distance_map['distances'][indices]
        
        # check collision
        if np.any(distances <= CRITICAL_RADIUS + VEHICLE_WIDTH/2):
            return float('inf')  # expected collision
        
        # check safe radius
        safety_mask = distances < SAFETY_RADIUS + VEHICLE_WIDTH/2
        if np.any(safety_mask):
            min_safety_dist = np.min(distances[safety_mask])
            return np.exp(SAFETY_RADIUS - min_safety_dist)
        
        # outside safe radius = 0 cost
        return 0.0

    def check_collision(self, trajectory: list, obstacles: list) -> bool:
        """
        collision check function
        """
        if obstacles is None or len(obstacles) == 0:
            return False  # no obstacle = safe
        
        # define vehicle size
        VEHICLE_LENGTH = 4.5  # vehicle length (m)
        VEHICLE_WIDTH = 2.0   # vehicle width (m)
        
        # convert obstacles to numpy array
        obstacles_array = np.array(obstacles)
        obstacle_tree = cKDTree(obstacles_array)
        
        # extract trajectory position coordinates
        traj_points = trajectory[:, 0:2]
        
        for i in range(len(traj_points)):
            if i < len(trajectory):
                yaw = trajectory[i, 2]
            else:
                yaw = trajectory[-1, 2]
            
            car_corners = self.get_vehicle_corners(traj_points[i], yaw, VEHICLE_LENGTH, VEHICLE_WIDTH)
            
            for corner in car_corners:
                distance, _ = obstacle_tree.query([corner], k=1)
                if distance[0] < 0.2:  # safe margin 20cm
                    return True  # collision!
            
            for j in range(4):
                edge_start = car_corners[j]
                edge_end = car_corners[(j+1)%4]
                
                if self.check_line_obstacle_collision(edge_start, edge_end, obstacles_array):
                    return True  # collision!
        
        for i in range(len(traj_points)-1):
            p1 = traj_points[i]
            p2 = traj_points[i+1]
            
            distance = np.linalg.norm(p2 - p1)
            if distance > 0.5:
                num_mid_points = int(distance / 0.5) + 1
                for j in range(1, num_mid_points):
                    ratio = j / num_mid_points
                    mid_point = p1 + (p2 - p1) * ratio

                    mid_yaw = trajectory[i, 2] + (trajectory[i+1, 2] - trajectory[i, 2]) * ratio

                    mid_corners = self.get_vehicle_corners(mid_point, mid_yaw, VEHICLE_LENGTH, VEHICLE_WIDTH)
                    
                    for corner in mid_corners:
                        distance, _ = obstacle_tree.query([corner], k=1)
                        if distance[0] < 0.2:  # safe margin
                            return True  # collision!
        
        return False  # all checks passed = safe

    def get_vehicle_corners(self, position: list, yaw: float, length: float, width: float) -> list:
        """
        calculate vehicle corners based on center, direction, and size
        """
        # vehicle center based corner relative positions (assume 6:4 front/rear length ratio)
        front_length = length * 0.6
        rear_length = length * 0.4
        half_width = width / 2.0
        
        # local coordinate system corner positions
        corners_local = [
            [front_length, half_width],   # right front
            [front_length, -half_width],  # left front
            [-rear_length, -half_width],  # left rear
            [-rear_length, half_width]    # right rear
        ]
        
        # convert to global coordinate system
        corners_global = []
        cos_yaw = np.cos(yaw)
        sin_yaw = np.sin(yaw)
        
        for local_corner in corners_local:
            # rotation transformation
            x_rotated = local_corner[0] * cos_yaw - local_corner[1] * sin_yaw
            y_rotated = local_corner[0] * sin_yaw + local_corner[1] * cos_yaw
            
            # parallel translation
            x_global = x_rotated + position[0]
            y_global = y_rotated + position[1]
            
            corners_global.append([x_global, y_global])
        
        return corners_global

    def check_line_obstacle_collision(self, line_start: list, line_end: list, obstacles: list, threshold: float = 0.2) -> bool:
        """
        check collision between line and obstacles
        """
        # line direction vector
        line_vector = np.array(line_end) - np.array(line_start)
        line_length = np.linalg.norm(line_vector)
        
        if line_length < 1e-6:  # if line length is close to 0, treat as point
            return False
        
        # normalized direction vector
        line_direction = line_vector / line_length

        for obstacle in obstacles:
            obstacle_to_start = np.array(obstacle) - np.array(line_start)

            projection_length = np.dot(obstacle_to_start, line_direction)
            
            # check if projection point is within line segment
            if 0 <= projection_length <= line_length:
                projection_point = np.array(line_start) + projection_length * line_direction

                distance = np.linalg.norm(np.array(obstacle) - projection_point)
                
                if distance < threshold:
                    return True  # collision!
        
        return False
