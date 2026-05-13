#!/usr/bin python3

# 2024 System Dynamics Lab (SDL) at Pusan National University
#
# Professor : Seunghun Baek
# Authors   : Jaewoon Lee (M.S student at SDL), email: jaewoon99@pusan.ac.kr
#             Jaewon Lee  (M.S student at SDL), email: risiowon@pusan.ac.kr

"""Implementation of A* Path Planning Algorithm"""

import numpy as np
import heapq
from typing import Tuple, List, Dict, Optional
import sys
import os
import matplotlib.pyplot as plt
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from core.base_planner import PathPlanner
from config import ASTAR_WEIGHT, ASTAR_MOVEMENT_DIRECTIONS, MAP_RESOLUTION
from scipy.ndimage import distance_transform_edt

class AStarPlanner(PathPlanner):
    """Implementation of A* algorithm"""
    
    def __init__(self, map_array: np.ndarray, safety_distance: int = 2, 
                 weight: float = ASTAR_WEIGHT, heuristic_type: str = 'manhattan',
                 original_map: np.ndarray = None, scale_factor: int = 1):
        super().__init__(map_array)
        self.weight = weight
        self.safety_distance = safety_distance
        self.heuristic_type = heuristic_type
        self.safety_map = self._precompute_safety_map()
        self.steps = 0
        self.fig = None
        self.ax = None
        self.original_map = original_map if original_map is not None else map_array
        self.scale_factor = scale_factor
        
        print("\nA* Planner Parameters:")
        print(f"Safety distance: {safety_distance} pixels")
        print(f"Weight: {weight}")
        print(f"Heuristic type: {heuristic_type}")
        if scale_factor > 1:
            print(f"Map downsampled by factor: {scale_factor}")

    def manhattan_heuristic(self, a: Tuple[int, int], b: Tuple[int, int]) -> float:
        """Manhattan distance heuristic
        |x1-x2| + |y1-y2|
        """
        return abs(b[0] - a[0]) + abs(b[1] - a[1])

    def euclidean_heuristic(self, a: Tuple[int, int], b: Tuple[int, int]) -> float:
        """Euclidean distance heuristic
        sqrt((x1-x2)^2 + (y1-y2)^2)
        """
        return np.sqrt((b[0] - a[0])**2 + (b[1] - a[1])**2)

    def octile_heuristic(self, a: Tuple[int, int], b: Tuple[int, int]) -> float:
        """Octile distance heuristic
        Combines diagonal and cardinal movements
        """
        dx = abs(b[0] - a[0])
        dy = abs(b[1] - a[1])
        return max(dx, dy) + (np.sqrt(2) - 1) * min(dx, dy)

    def chebyshev_heuristic(self, a: Tuple[int, int], b: Tuple[int, int]) -> float:
        """Chebyshev distance heuristic
        max(|x1-x2|, |y1-y2|)
        """
        return max(abs(b[0] - a[0]), abs(b[1] - a[1]))

    def weighted_heuristic(self, a: Tuple[int, int], b: Tuple[int, int]) -> float:
        """Weighted heuristic
        Applies weight to basic Manhattan distance for faster but potentially suboptimal paths
        """
        base_cost = abs(b[0] - a[0]) + abs(b[1] - a[1])
        return self.weight * base_cost

    def heuristic(self, a: Tuple[int, int], b: Tuple[int, int]) -> float:
        """Select and apply the chosen heuristic function"""
        heuristic_functions = {
            'manhattan': self.manhattan_heuristic,
            'euclidean': self.euclidean_heuristic,
            'octile': self.octile_heuristic,
            'chebyshev': self.chebyshev_heuristic,
            'weighted': self.weighted_heuristic
        }
        
        if self.heuristic_type not in heuristic_functions:
            print(f"Warning: Unknown heuristic type '{self.heuristic_type}'. Using Manhattan distance.")
            return self.manhattan_heuristic(a, b)
            
        return heuristic_functions[self.heuristic_type](a, b)
    
    def _precompute_safety_map(self) -> np.ndarray:
        """Precompute safety distance map for obstacle avoidance using distance transform"""
        obstacle_map = (self.map == 0).astype(np.uint8)
        dist_map = distance_transform_edt(1 - obstacle_map)
        safety_map = (dist_map > self.safety_distance).astype(np.uint8)
        return safety_map
    
    def is_valid_point(self, point: Tuple[int, int]) -> bool:
        """Validity check"""
        x, y = point
        return (0 <= x < self.height and 
                0 <= y < self.width and 
                self.safety_map[x, y] == 1)
    
    def get_neighbors(self, pos: Tuple[int, int]) -> List[Tuple[int, int]]:
        """Return valid neighboring positions"""
        neighbors = []
        for dx, dy in ASTAR_MOVEMENT_DIRECTIONS:
            new_pos = (pos[0] + dx, pos[1] + dy)
            if self.is_valid_point(new_pos):
                neighbors.append(new_pos)
        return neighbors
    
    def get_move_cost(self, current: Tuple[int, int], next_pos: Tuple[int, int]) -> float:
        """Calculate cost of moving from current to next position"""
        dx = abs(next_pos[0] - current[0])
        dy = abs(next_pos[1] - current[1])
        return np.sqrt(2) if dx == 1 and dy == 1 else 1.0
    
    def DrawMap(self, start: Tuple[int, int], goal: Tuple[int, int]):
        resolution = MAP_RESOLUTION
        self.fig, self.ax = plt.subplots(figsize=(10, 10))
        
        # Use the original map for visualization
        self.ax.imshow(self.original_map, cmap='gray', origin='upper')
        
        # If downsampling is done, convert the start and goal points to the original scale
        vis_start = start
        vis_goal = goal
        if self.scale_factor > 1:
            vis_start = (start[0] * self.scale_factor, start[1] * self.scale_factor)
            vis_goal = (goal[0] * self.scale_factor, goal[1] * self.scale_factor)
            
        self.ax.scatter(vis_goal[1], vis_goal[0], color='red', s=200, label='GOAL')
        self.ax.scatter(vis_start[1], vis_start[0], color='green', s=200, label='START')
        
        self.ax.set_xlabel('x [pixel]', fontsize=14)
        self.ax.set_ylabel('y [pixel]', fontsize=14)
        ax_top = self.ax.secondary_xaxis('top', functions=(lambda x: x * resolution, lambda x: x / resolution))
        ax_top.set_xlabel('X [meters]', fontsize=14)
        ax_right = self.ax.secondary_yaxis('right', functions=(lambda y: y * resolution, lambda y: y / resolution))
        ax_right.set_ylabel('Y [meters]', fontsize=14)
        self.ax.set_title(f'Generated 2D Off-road Map (Resolution: {resolution} m/pixel)', fontsize=16)
        self.ax.legend(loc='lower right', fontsize=14, framealpha=0.7)
        info_box_x = 150  
        info_box_y = 150
        text_content = f' === A* PATH PLANNER === \n Nodes explored:  \n Path Length: '
        plt.text(
                    info_box_x,
                    info_box_y,
                    text_content,
                    fontsize=16,
                    color='black',
                    ha='left',
                    va='top',
                    bbox=dict(
                                boxstyle='round,pad=0.5',
                                facecolor='white',
                                edgecolor='black',
                                alpha=0.7
            )
        )
        plt.tight_layout()
        
    def DrawPath(self, path: List[Tuple[int, int]], total_nodes: int, tot_cost: float):
        """Draw final path"""
        m = 4
        l = 3
        
        vis_path = np.array(path)
        if self.scale_factor > 1:
            vis_path = np.array([(p[0] * self.scale_factor, p[1] * self.scale_factor) for p in path])
        
        self.ax.plot(vis_path[:,1], vis_path[:,0], 'r.-', linewidth=l, markersize=m)
        
        info_box_x = 150  
        info_box_y = 150
        text_content = f' === A* PATH PLANNER === \n Nodes explored: {total_nodes}\n Path Length: {tot_cost*MAP_RESOLUTION:.2f} [m]'
        plt.text(
            info_box_x,
            info_box_y,
            text_content,
            fontsize=16,
            color='black',
            ha='left',
            va='top',
            bbox=dict(
                boxstyle='round,pad=0.5',
                facecolor='white',
                edgecolor='black',
                alpha=0.7
            )
        )
        plt.pause(0.001)
    
    def plan(self, start: Tuple[int, int], goal: Tuple[int, int]) -> np.ndarray:
        """Plan path from start to goal using A* algorithm"""
        self.DrawMap(start, goal)
        
        if not self.is_valid_point(start):
            print(f"Error: Start point {start} is invalid!")
            return np.array([])
        if not self.is_valid_point(goal):
            print(f"Error: Goal point {goal} is invalid!")
            return np.array([])
            
        frontier = []
        heapq.heappush(frontier, (0, start))
        came_from = {start: None}
        cost_so_far = {start: 0}
        self.steps = 0
        nodes_explored = 0
        
        while frontier:
            self.steps += 1
            current = heapq.heappop(frontier)[1]
            nodes_explored += 1
            
            # Print progress every 1000 iterations
            if self.steps % 1000 == 0:
                print(f"Iteration {self.steps}, Nodes explored: {nodes_explored}")
            
            if current == goal:
                break
                
            for next_pos in self.get_neighbors(current):
                new_cost = cost_so_far[current] + self.get_move_cost(current, next_pos)
                
                if next_pos not in cost_so_far or new_cost < cost_so_far[next_pos]:
                    cost_so_far[next_pos] = new_cost
                    priority = new_cost + self.heuristic(next_pos, goal)
                    heapq.heappush(frontier, (priority, next_pos))
                    came_from[next_pos] = current
        
        # Path reconstruction
        if current != goal:
            print("\nFailed to reach goal")
            return np.array([])
        
        path = []
        while current is not None:
            path.append(current)
            current = came_from.get(current)
        path.reverse()
        
        print(f"\nGoal reached after {self.steps} iterations!")
        print(f"Path found with {len(path)} points")
        print(f"Total nodes explored: {nodes_explored}")
        
        path_array = np.array(path)
        total_cost = cost_so_far[goal]
        self.DrawPath(path_array, nodes_explored, total_cost)
        
        # Non-blocking mode
        plt.ion()  # Enable interactive mode
        plt.show(block=False)  # Don't block execution
        plt.pause(0.1)  # Just update the plot
        
        return path_array