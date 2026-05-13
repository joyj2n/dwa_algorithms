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

"""RRT path planning algorithm implementation"""

import numpy as np
from typing import Tuple, Optional, List, Dict
from core.base_planner import PathPlanner
import cv2
from scipy.spatial import cKDTree
import matplotlib.pyplot as plt
from config import MAP_RESOLUTION
from random import randint, random, seed

class RRTPlanner(PathPlanner):
    def __init__(self, 
                map_array: np.ndarray,
                step_size: float,
                max_iterations: int,
                goal_sample_rate: float,
                goal_threshold: float,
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
        self.safety_distance = safety_distance
        self.timepause = timepause
        self.height, self.width = self.map.shape
        # self.rng = np.random.RandomState(seed=random_seed)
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
        print("\nRRT Planner Parameters:")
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
        if hasattr(self, 'sample_artist'):
            self.sample_artist.remove()
            del self.sample_artist

    def DrawSteer(self, node_nearest: Tuple[int, int], sample):
        l = 1
        self.steer_artist, = self.ax.plot([node_nearest[1], sample[1]],[node_nearest[0], sample[0]],'--', linewidth = l, color = 'darkviolet')

    def RemoveSteer(self):
        if hasattr(self, 'steer_artist'):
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
        if hasattr(self, 'tree_artist'):
            self.ax.tree_artist.remove()
            del self.ax.tree_artist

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

###############################################################################################
################################  ↑↑ Do not touch the code ↑↑  ################################
###############################################################################################


###############################################################################################
################################     ↓↓ RRT Practice ↓↓     ###################################
###############################################################################################

# Initialize(start) -> nodes, costs, patents, tree
    def Initialize(self, start: Tuple[int, int]):
        self.nodes = [start]                        # Type: List[Tuple[int, int]]
        self.costs[start] = 0                       # Type: Dict[Tuple[int, int], float]
        self.parents[start] = None                  # Type: Dict[Tuple[int, int], Optional[Tuple[int, int]]]
        self.tree = cKDTree(np.array([start]))      # Type: Optional[cKDTree]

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

# ============================================================================================
# >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>> [TODO.1: Dist] <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<< 
# ============================================================================================
# Dist(from_point, to_point) -> distance
    def Dist(self, from_point: Tuple[int, int], to_point: Tuple[int, int]) -> float:
        """
        A function that calculates Euclidean distance between two points.
        :param from_point: (x1, y1)
        :param to_point: (x2, y2)
        :return: distance between points

        [TODO.1] Complete the function "Dist"
        --------------------------------------------------------------------------------------
        Hints:
        - (1) Use the function 'np.sqrt' to calculate the square root.
        - (2) Return the distance you calculated.
        --------------------------------------------------------------------------------------
        """
        dist = np.sqrt((from_point[0] - to_point[0])**2 + (from_point[1] - to_point[1])**2)                                 # (1) write here
        return dist                          # (2) write here

# ============================================================================================
# >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>> [TODO.2: Steer] <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<< 
# ============================================================================================
# Steer(q_nearest, q_rand) -> q_new
    def Steer(self, q_nearest: Tuple[int, int], q_rand: Tuple[int, int]) -> Tuple[int, int]:
        """
        A function that steers from q_nearest to q_rand with a step size.
        :param q_nearest: nearest node
        :param q_rand: random node
        :return q_new: new node
        
        [TODO.2] Complete the function "Steer"
        --------------------------------------------------------------------------------------
        Description:
        - If the distance between q_nearest and q_rand is less than or equal to the step size, return q_rand.
        - Otherwise, calculate the ratio of the distance between q_nearest and q_rand to the step size.
        - Calculate the new node q_new by adding the ratio to the coordinates of q_nearest.
        - Return the new node q_new.

        Hints:  
        - (1) Use the function 'self.Dist(point1, point2)' you've just implemented in [TODO.1].
        - (2) If the distance between q_nearest and q_rand is less than or equal to the step size, return q_rand.
                -> write 'self.step_size' to call the step size.
        - (3) Otherwise, calculate the ratio of the distance between q_nearest and q_rand to the step size.
        - (4) Calculate the new node q_new using the ratio (the function 'round' is used to convert q_new coordinates to integer).
        --------------------------------------------------------------------------------------      
        """
        dist = self.Dist(q_nearest, q_rand)                              # (1) write here
        if dist <= self.step_size:                         # (2) write here
            return q_rand                          # (2) write here
        else:
            ratio = self.step_size / dist                         # (3) write here
            q_new_x = round(q_nearest[0] + ratio*(q_rand[0] - q_nearest[0]))                # (4) write here
            q_new_y = round(q_nearest[1] + ratio*(q_rand[1] - q_nearest[1]))                # (4) write here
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

# ============================================================================================
# >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>> [TODO.3: AddNode] <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<< 
# ============================================================================================
# AddNode(q_new, q_nearest) -> None
    def AddNode(self, q_new: Tuple[int, int], q_nearest: Tuple[int, int]):
        """
        A function that adds a new node to the tree.
        :param q_new: new node
        :param q_nearest: nearest node
        
        [TODO.3] Complete the function "AddNode"
        --------------------------------------------------------------------------------------
        Description:
        - Add the new node q_new to the tree involves the following steps:
            (1) Add the new node q_new to the tree.
            (2) Set the parent of q_new to q_nearest.
            (3) Set the cost of q_new to the cost of q_nearest plus the distance between q_nearest and q_new.

        Hints:  
        - (1) Use the function 'self.nodes.append(node)' to add the node to the tree(array of nodes).
        - (2) To set a parent node, use the parents dictionary by assigning the parent node to the key of the child node
                : 'self.parents[child_node] = parent_node'
        - (3) To set a cost of a node, use the costs dictionary by assigning the cost to the key of the node:
                : 'self.costs[node] = cost'
                In this case, the cost of new added node 'q_new' can be calculated by the (cost of q_nearest) + (distance between q_nearest and q_new).
        --------------------------------------------------------------------------------------
        """
        self.nodes.append(q_new)   # (1) write here
        self.parents[q_new] = q_nearest   # (2) write here
        self.costs[q_new] = self.costs[q_nearest] + self.Dist(q_nearest, q_new)   # (3) write here
        self.tree = cKDTree(np.array(self.nodes)) # update the tree for visualization

# GoalReached(q_new, goal) -> bool
    def GoalReached(self, q_new: Tuple[int, int], goal: Tuple[int,int]) -> bool:
        goal_dist = self.Dist(q_new, goal)
        return goal_dist <= self.goal_threshold 

# ============================================================================================
# >>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>> [TODO.4: GeneratePath] <<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<<
# ============================================================================================
# GeneratePath(q_new, start, goal) -> path, total_cost   
    def GeneratePath(self, q_new: Tuple[int, int], start: Tuple[int, int], goal: Tuple[int, int]) -> Tuple[np.ndarray, float]:
        """
        A function that generates a path from the start node to the goal node.
        :param q_new: new node
        :param start: start node
        :param goal: goal node
        :return path: path from start to goal
        :return total_cost: total cost of the path

        [TODO.4] Complete the function "GeneratePath"
        --------------------------------------------------------------------------------------
        Description:
        - Generate a path from the start node to the goal node involves the following steps:
            (1) Add the goal node to the tree.
            (2) Set the parent of the goal node to the lastly added node in the tree.
            (3) Set the cost of the goal node to the cost of the lastly added node in the tree plus the distance between the lastly added node in the tree and the goal node.
            (4) Generate a path from the goal node to the start node.
            (5) Reverse the path.
            (6) Return the path and the total cost.

        Hints:  
        - (1) Use the function 'self.nodes.append(node)' to add the goal node to the tree.
        - (2) To set a parent node, use the parents dictionary by assigning the parent node to the key of the child node
                : 'self.parents[child_node] = parent_node'
        - (3) To set a cost of a node, use the costs dictionary by assigning the cost to the key of the node:
                : 'self.costs[node] = cost'
                In this case, the cost of new added node 'q_new' can be calculated by the (cost of q_new) + (distance between q_new and goal).
        - (4-1) Update the current node to the parent of the current node. 
                -> Use 'self.parents[node]' to get the parent of the node.
        - (4-2) Append the current node to the path.
                -> Use 'path.append(node)' to add the node to the path.
        """
        # If the new node is equal to the goal node, no connection is needed between the goal node and the new node.
        if q_new == goal:
            goal = q_new  
        else: 
            self.nodes.append(goal)    # (1) write here
            self.parents[goal] = q_new    # (2) write here
            self.costs[goal] = self.costs[q_new] + self.Dist(q_new, goal)    # (3) write here
        path = [goal]
        current = goal
        while self.parents[current] is not None:  # !!! Do not have to correct the 'None'. Just leave it as it is!!! (Parent of the start node is 'None')
            current = self.parents[current]   # (4-1) write here
            path.append(current)             # (4-2) write here
        path.append(start)   # append the start node to the path
        path.reverse()       # (5) Reverse the path.
        return np.array(path), self.costs[goal]
        
###############################################################################################
################################  ↑↑ RRT Practice ↑↑  #########################################
###############################################################################################


###############################################################################################
################################     ↓↓ Do not touch the code ↓↓  #############################
###############################################################################################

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
                if self.GoalReached(q_new, goal):
                    path, tot_cost = self.GeneratePath(q_new, start, goal)
                    self.DrawTree()
                    self.DrawPath(path, i+1, tot_cost)
                    print('Successfully found a path!\n')
                    break
            else: 
                if self.timepause > 0:
                    self.RemoveSample()
                    self.RemoveSteer()
        if path is None:
            self.DrawTree()
            print('Failed to find a path...\n')
            plt.show()
            return None
        plt.pause(0.001)
        return path      
