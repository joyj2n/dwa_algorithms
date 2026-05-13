#!/usr/bin python3

# 2024 System Dynamics Lab (SDL) at Pusan National University
#
# Professor : Seunghun Baek
# Authors   : Jaewoon Lee (M.S student at SDL), email: jaewoon99@pusan.ac.kr
#             Jaewon Lee  (M.S student at SDL), email: risiowon@pusan.ac.kr
#             Huijin Jo   (M.S student at SDL), email: dydwls7977@pusan.ac.kr

###############################################################################################
################################  ↓↓ Do not touch the code ↓↓  ################################
###############################################################################################

"""RRT* path planning algorithm implementation"""

import numpy as np
from typing import Tuple, Optional, List, Dict
from core.base_planner import PathPlanner
import cv2
from scipy.spatial import cKDTree
import matplotlib.pyplot as plt
from config import MAP_RESOLUTION
from random import randint, random, seed

class RRTStarPlanner(PathPlanner):
    def __init__(self, 
                map_array: np.ndarray,
                step_size: float,
                max_iterations: int,
                goal_sample_rate: float,
                goal_threshold: float,
                neighbor_radius: float,
                safety_distance: int,
                random_seed: Optional[int] = None,
                timepause: Optional[float] = 0):
        
        super().__init__(map_array)
        
        # Set random seed
        if random_seed is not None:
            seed(random_seed)
            np.random.seed(random_seed)
        
        # Common parameters
        self.map = map_array
        self.step_size = int(step_size)
        self.max_iterations = max_iterations
        self.goal_sample_rate = goal_sample_rate
        self.goal_threshold = goal_threshold
        self.neighbor_radius = neighbor_radius
        self.safety_distance = safety_distance
        self.timepause = timepause
        self.height, self.width = self.map.shape
        self.sample_artist = None
        self.steer_artist = None

        # Create safety map
        if self.safety_distance > 0:
            obstacles = (self.map == 0).astype(np.uint8)
            dist_transform = cv2.distanceTransform(1 - obstacles, cv2.DIST_L2, 5)
            self.safe_map = (dist_transform > safety_distance).astype(np.uint8)
        else:
            self.safe_map = self.map.copy()

        # Tree data structures
        self.nodes = []  # Type: List[Tuple[int, int]]
        self.costs = {}  # Type: Dict[Tuple[int, int], float]
        self.parents = {}  # Type: Dict[Tuple[int, int], Optional[Tuple[int, int]]]
        self.tree = None  # Type: Optional[cKDTree]
        
        # Print parameters
        print("\nRRTstar Planner Parameters:")
        print(f"Step size: {step_size} [pixels]")
        print(f"Max iterations: {max_iterations}")
        print(f"Goal sample rate: {goal_sample_rate}")
        print(f"Goal threshold: {goal_threshold} [pixels]")
        print(f"Safety distance: {safety_distance} [pixels]")
        print(f"Random seed: {random_seed}")
    
    def DrawMap(self, start: Tuple[int, int], goal: Tuple[int, int]):
        resolution = MAP_RESOLUTION
        self.fig, self.ax = plt.subplots(figsize=(10, 10))
        self.ax.imshow(self.map, cmap='gray', origin='upper')
        self.ax.scatter(goal[1], goal[0], color='red', s=200, label='GOAL')
        self.ax.scatter(start[1], start[0], color='green', s=200, label='START')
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
        text_content = f' === RRT PATH PLANNER === \n Total Iteration:  \n Path Length: '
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

    def DrawSample(self,sample):
        m = 7
        self.sample_artist, = self.ax.plot(sample[1],sample[0],'+', markersize = m, color = 'darkviolet')

    def RemoveSample(self):
        if hasattr(self, 'sample_artist') and self.sample_artist is not None:
            self.sample_artist.remove()
            del self.sample_artist

    def DrawSteer(self, node_nearest: Tuple[int, int], sample):
        l = 1
        self.steer_artist, = self.ax.plot([node_nearest[1], sample[1]],[node_nearest[0], sample[0]],'--', linewidth = l, color = 'darkviolet')

    def RemoveSteer(self):
        if hasattr(self, 'steer_artist') and self.steer_artist is not None:
            self.steer_artist.remove()
            del self.steer_artist

    def DrawTree(self):
        m = 3  # marker size
        l = 1  # line width
        for node in self.nodes:
            parent = self.parents.get(node)
            if parent is not None:
                self.tree_artist, = self.ax.plot([node[1], parent[1]], [node[0], parent[0]], 'b.-', linewidth=l, markersize=m)

    def RemoveTree(self):
        if hasattr(self, 'tree_artist') and self.tree_artist is not None:
            self.tree_artist.remove()
            del self.tree_artist

    def DrawNeighbor(self, point: Tuple[int, int]):
        l = 1
        theta = np.linspace(0,2*np.pi,100)
        x_c, y_c = point
        x_cir = x_c + self.neighbor_radius*np.cos(theta)
        y_cir = y_c + self.neighbor_radius*np.sin(theta)
        self.neighbor_artist, = self.ax.plot(y_cir, x_cir, 'g', linewidth = l)

    def RemoveNeighbor(self):
        if hasattr(self, 'neighbor_artist') and self.neighbor_artist is not None:
            self.neighbor_artist.remove()
            del self.neighbor_artist


    def DrawPath(self, path: List[Tuple[int, int]], iteration: int, tot_cost: float):
        m = 4
        l = 3
        if tot_cost is not None:
            self.ax.plot(path[:,1], path[:,0], 'r.-', linewidth=l, markersize=m)
        info_box_x = 150  
        info_box_y = 150
        text_content = f' === RRT PATH PLANNER === \n Total Iteration: {iteration}\n Path Length: {tot_cost*MAP_RESOLUTION:.2f} [m]'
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

# Initialize(start) -> nodes, costs, patents, tree
    def Initialize(self, start: Tuple[int, int]):
        self.nodes = [start]                         # Type: List[Tuple[int, int]]
        self.costs[start] = 0                        # Type: Dict[Tuple[int, int], float]
        self.parents[start] = None                   # Type: Dict[Tuple[int, int], Optional[Tuple[int, int]]]
        self.tree = cKDTree(np.array([start]))       # Type: Optional[cKDTree]

# Sample(goal) -> q_rand
    def Sample(self, goal: Tuple[int, int]) -> Tuple[int, int]:
        if random() < self.goal_sample_rate:
            return goal
        else:
            return (randint(0, self.height-1), randint(0, self.width-1))

# Nearest(q_rand) -> q_nearest
    def Nearest(self, q_rand: Tuple[int, int]) -> Tuple[int, int]:
        distance, index = self.tree.query(q_rand, k=1)
        return self.nodes[index]

# Dist(from_point, to_point) -> distance
    def Dist(self, from_point: Tuple[int, int], to_point: Tuple[int, int]) -> float:
        return np.sqrt(np.sum((np.array(from_point) - np.array(to_point))**2))

# Steer(q_nearest, q_rand) -> q_new
    def Steer(self, q_nearest: Tuple[int, int], q_rand: Tuple[int, int]) -> Tuple[int, int]:
        dist = self.Dist(q_nearest, q_rand)
        if dist <= self.step_size:
            return q_rand
        else:
            ratio = self.step_size / dist
            q_new_x = round(q_nearest[0]+ratio*(q_rand[0]-q_nearest[0]))
            q_new_y = round(q_nearest[1]+ratio*(q_rand[1]-q_nearest[1]))
            return (q_new_x, q_new_y)

# ValidPoint(point) -> bool
    def ValidPoint(self, point: Tuple[int, int]) -> bool:
        x, y = point
        return (0 <= x < self.height) and (0 <= y < self.width)

# CollisionFree(from_point, to_point) -> bool   
    def CollisionFree(self, from_point: Tuple[int, int], to_point: Tuple[int,int]) -> bool:
        x0, y0 = from_point
        x1, y1 = to_point
        dx = x1 - x0
        dy = y1 - y0
        sx = 1 if dx > 0 else -1
        sy = 1 if dy > 0 else -1
        # initialize
        x, y = x0, y0
        # Same point
        if dx == 0 and dy == 0:
            return False
        # Horizontal or vertical line
        if dx == 0 or dy == 0:
            if dx == 0:
                while y != y1 + sy:
                    if self.safe_map[x,y] == 0:
                        return False
                    y += sy
                return True
            else:
                while x != x1 + sx:
                    if self.safe_map[x,y] == 0:
                        return False
                    x += sx
                return True
        # Diagonal line
        if abs(dx) >= abs(dy):
            while x != x1 + sx:
                if self.safe_map[x,y] == 0:
                    return False
                x += sx
                y = round((dy/dx)*(x - x0) + y0)
            return True
        # Diagonal line 
        if abs(dy) > abs(dx):
            while y != y1 + sy:
                if self.safe_map[x,y] == 0:
                    return False
                y += sy
                x = round((dx/dy)*(y - y0) + x0)
            return True

# AddNode(q_new, q_nearest) -> None
    def AddNode(self, q_new: Tuple[int, int], q_nearest: Tuple[int, int]):
        self.nodes.append(q_new)
        self.parents[q_new] = q_nearest
        self.costs[q_new] = self.costs[q_nearest] + self.Dist(q_nearest, q_new)
        self.tree = cKDTree(np.array(self.nodes)) # update for visualization

###############################################################################################
################################  ↑↑ Do not touch the code ↑↑  ################################
###############################################################################################

###############################################################################################
################################     ↓↓ RRT Practice ↓↓     ###################################
###############################################################################################

# GetNeighbors(q_new) -> neighbors_indices
    def GetNeighbors(self, q_new: Tuple[int, int]) -> List[int]:
        neighbors_indices = self.tree.query_ball_point(q_new, r = self.neighbor_radius)
        return neighbors_indices

# ============================================================================================
# >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>> [TODO.1: ChooseParent] <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<
# ============================================================================================
# ChooseParent(q_new) -> None
    def ChooseParent(self, q_new: Tuple[int, int]):
        """
        A function that chooses the parent of the new node.
        :param q_new: new node
        :return: None

        [TODO.1] Complete the function "ChooseParent"
        --------------------------------------------------------------------------------------
        Description:
        - Choose the parent of the new node that has the minimum cost.
        - Update the parent and the cost of the new node.
        - Update the tree.

        Hints:
        - See the [PDF file] and follow the steps of 'ChooseParent()-Pseudocode'.
        - You can get the indices of the neighbors of the node by using the function 'GetNeighbors' which is implemented above.
        - (1) Iterate over the neighbors of the new node.
        - (2) Get the neighbor node from 'self.nodes[]' by using the 'idx' 
        - (3) Calculate the new cost by using the function 'Dist'.
        - (4) Compare the new cost with the current minimum cost to find the lowest cost.
        - (5) Update the parent and the cost of the new node.
        """ 

        neighbors_indices = self.GetNeighbors(q_new) # Get the neighbors of the new node
        q_parent = self.parents[q_new] # Initialize the parent of the new node
        cost_min = self.costs[q_new] # Initialize the minimum cost
        for idx in neighbors_indices: # (1) write here
            q_neighbor = self.nodes[idx] # (2) write here
            if self.CollisionFree(q_neighbor, q_new): # Check if the path between the neighbor and the new node is collision free
                cost_new = self.costs[q_neighbor] + self.Dist(q_neighbor, q_new) # (3) write here
                if cost_new < cost_min: # (4) write here
                    q_parent = q_neighbor # (5) write here
                    cost_min = cost_new # (5) write here
        self.parents[q_new] = q_parent # (5) write here
        self.costs[q_new] = cost_min # (5) write here
        self.tree = cKDTree(np.array(self.nodes))

# ============================================================================================
# >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>> [TODO.2: Rewire] <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<
# ============================================================================================
# Rewire(q_new) -> None 
    def Rewire(self, q_new: Tuple[int, int]):
        """
        A function that rewires the tree.
        :param q_new: new node
        :return: None

        [TODO.2] Complete the function "Rewire"
        --------------------------------------------------------------------------------------
        Description:
        - Rewire the tree to find the minimum cost path.
        - Update the parent and the cost of the neighbor nodes.
        - Update the tree.

        Hints:
        - See the [PDF file] and follow the steps of 'Rewire()-Pseudocode'.
        - You can get the indices of the neighbors of the node by using the function 'GetNeighbors' which is implemented above.
        - (1) Iterate over the neighbors of the new node.
        - (2) Get the neighbor node from 'self.nodes[]' by using the 'idx' 
        - (3) Calculate the new cost by using the function 'Dist'.
        - (4) Compare the new cost with the neighbor's current cost to see if q_new can be a better parent.
        - (5) Update the parent and the cost of each neighbor node.
        """ 
        neighbors_indices = self.GetNeighbors(q_new)
        for idx in neighbors_indices: # (1) write here
            q_neighbor = self.nodes[idx]# (2) write here  
            if self.CollisionFree(q_neighbor, q_new): # Check if the path between the neighbor and the new node is collision free
                cost_new = self.costs[q_new] + self.Dist(q_new, q_neighbor) # (3) write here
                if cost_new < self.costs[q_neighbor]: # (4) write here
                    self.parents[q_neighbor] = q_new # (5) write here
                    self.costs[q_neighbor] = cost_new # (5) write here
        self.tree = cKDTree(np.array(self.nodes))

###############################################################################################
################################  ↑↑ RRT* Practice ↑↑  #########################################
###############################################################################################


###############################################################################################
################################     ↓↓ Do not touch the code ↓↓  #############################
###############################################################################################

# GoalReached(q_new, goal) -> bool
    def GoalReached(self, q_new: Tuple[int, int], goal: Tuple[int,int]) -> bool:
        goal_dist = self.Dist(q_new, goal)
        return goal_dist <= self.goal_threshold 

# GenerateOptimalPath(start, goal) -> path, total_cost   
    def GenerateOptimalPath(self, start: Tuple[int, int], goal: Tuple[int, int]) -> Optional[Tuple[np.ndarray, float]]:
        min_cost = float('inf')
        candidate_indices = self.tree.query_ball_point(goal, r = self.goal_threshold)
        if candidate_indices:
            for idx in candidate_indices:
                node_candidate = self.nodes[idx]
                total_cost = self.costs[node_candidate] + self.Dist(node_candidate, goal)
                if total_cost < min_cost:
                    min_cost = total_cost
                    optimal_goal_parent_idx = idx
            optimal_goal_parent_node = self.nodes[optimal_goal_parent_idx]
            if goal == optimal_goal_parent_node:
                goal = optimal_goal_parent_node
            else:
                self.parents[goal] = optimal_goal_parent_node
                self.costs[goal] = min_cost
            path = [goal]  
            current = self.parents[goal]
            while self.parents[current] is not None:
                path.append(current)
                current = self.parents[current]
            path.append(start)
            path.reverse()
            return np.array(path), self.costs[goal]
        else: 
            return None, None
        
    
# Plan(start, goal) -> path 
    def plan(self, start: Tuple[int, int], goal: Tuple[int, int]) -> Optional[np.ndarray]:  
        self.DrawMap(start, goal)
        self.Initialize(start)
        path = None 
        for i in range(self.max_iterations):
            if i % 100 == 0: 
                print(f"Progress: {i} iterations")
            q_rand = self.Sample(goal)
            q_nearest = self.Nearest(q_rand) 
            if self.timepause > 0:
                self.DrawSample(q_rand)
                self.DrawSteer(q_nearest, q_rand)
                plt.pause(self.timepause)
            q_new = self.Steer(q_nearest, q_rand)
            if self.ValidPoint(q_new) and self.CollisionFree(q_nearest,q_new):
                self.AddNode(q_new, q_nearest)
                if self.timepause > 0:
                    self.RemoveSteer()
                    self.RemoveSample()
                    self.RemoveTree()
                    self.DrawTree()
                    plt.pause(self.timepause)   
                self.ChooseParent(q_new)
                if self.timepause > 0:
                    self.DrawNeighbor(q_new)
                    plt.pause(self.timepause)
                    self.RemoveTree()
                    self.DrawTree()
                    plt.pause(self.timepause)
                self.Rewire(q_new)
                if self.timepause > 0:
                    self.RemoveTree()
                    self.DrawTree()
                    plt.pause(self.timepause)
                    self.RemoveNeighbor()
            self.RemoveSample()
            self.RemoveSteer()
        path, tot_cost = self.GenerateOptimalPath(start, goal)
        if path is None:
            self.DrawTree()
            print('Failed to find a path...\n')
            plt.show()
            return None
        else: 
            self.DrawTree()
            self.DrawPath(path, i+1, tot_cost)
            print('Successfully found a path!\n')
        plt.pause(0.001)
        return path      
