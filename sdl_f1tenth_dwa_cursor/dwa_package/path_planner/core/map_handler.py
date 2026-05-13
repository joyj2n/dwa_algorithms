#!/usr/bin python3

# 2024 System Dynamics Lab (SDL) at Pusan National University
#
# Professor : Seunghun Baek
# Authors   : Jaewoon Lee (M.S student at SDL), email: jaewoon99@pusan.ac.kr
#             Jaewon Lee  (M.S student at SDL), email: risiowon@pusan.ac.kr

"""Map handling utilities"""

import numpy as np
from PIL import Image
import yaml
from typing import Tuple, Dict
import sys
import os
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from config import OBSTACLE_THRESHOLD
from utils.coordinate_transform import CoordinateTransformer

class MapHandler:
    def __init__(self):
        self.resolution = None
        self.origin = None
        self.origin_x = 0
        self.origin_y = 0
        self.origin_yaw = 0

        self.transformer = None
        self.yaml_info = None
    
    
    def load_yaml(self, yaml_path: str) -> Dict:
        """Load and parse yaml file"""
        with open(yaml_path, 'r') as f:
            self.yaml_info = yaml.safe_load(f)
        
        # Create coordinate transformer
        # resolution = self.yaml_info.get('resolution', 0.05)
        # origin = self.yaml_info.get('origin', [0, 0, 0])
        self.transformer = CoordinateTransformer(yaml_path)
        
        
        
        return self.yaml_info



    def world_to_map(self, wx: float, wy: float) -> Tuple[int, int]:
        """Convert world coordinates to map coordinates"""
        if self.transformer is None:
            raise ValueError("Map info not loaded. Call load_yaml first.")
        return self.transformer.world_to_map(wx, wy)
    
    def map_to_world(self, px: int, py: int) -> Tuple[float, float]:
        """Convert map coordinates to world coordinates"""
        if self.transformer is None:
            raise ValueError("Map info not loaded. Call load_yaml first.")
        return self.transformer.map_to_world(px, py)
    
    def convert_path_to_world(self, path: np.ndarray) -> np.ndarray:
        """Convert path from map coordinates to world coordinates
        
        Args:
            path: numpy array of shape (N, 2) containing [[x1,y1], [x2,y2], ...]
            
        Returns:
            numpy array of shape (N, 2) with world coordinates
        """
        if self.transformer is None:
            raise ValueError("Map info not loaded. Call load_yaml first.")
        world_points = np.array([self.transformer.map_to_world(p[0], p[1]) for p in path])
        return world_points
    
    def convert_path_to_map(self, path: np.ndarray) -> np.ndarray:
        """Convert path from world coordinates to map coordinates
        
        Args:
            path: numpy array of shape (N, 2) containing [[x1,y1], [x2,y2], ...]
            
        Returns:
            numpy array of shape (N, 2) with map coordinates
        """
        if self.transformer is None:
            raise ValueError("Map info not loaded. Call load_yaml first.")
        map_points = np.array([self.transformer.world_to_map(p[0], p[1]) for p in path])
        return map_points

    @staticmethod
    def load_pgm(filepath: str) -> np.ndarray:
        """
        Load a PGM file and convert it to numpy array
        
        Args:
            filepath: Path to the PGM file
            
        Returns:
            numpy.ndarray: 2D array representing the map (0: obstacle, 1: free space)
        """
        # Load the PGM file
        pgm_map = np.array(Image.open(filepath))
        
        # Print map statistics for debugging
        print(f"\nMap Statistics:")
        print(f"Shape: {pgm_map.shape}")
        print(f"Value range: [{np.min(pgm_map)}, {np.max(pgm_map)}]")
        unique_values = np.unique(pgm_map)
        print(f"Unique values: {unique_values}")
        
        # Convert to binary map (0: obstacle, 1: free space)
        binary_map = (pgm_map > OBSTACLE_THRESHOLD).astype(np.uint8)
        
        # Print conversion statistics
        free_space_ratio = np.sum(binary_map) / binary_map.size * 100
        print(f"Free space: {free_space_ratio:.2f}%")
        print(f"Obstacle space: {100 - free_space_ratio:.2f}%")
        
        return binary_map
    
    @staticmethod
    def save_pgm(array: np.ndarray, filepath: str):
        """
        Save a numpy array as PGM file
        
        Args:
            array: 2D numpy array
            filepath: Output file path
        """
        # Convert binary map back to PGM format (0: obstacle, 255: free space)
        pgm_map = array * 255
        Image.fromarray(pgm_map.astype(np.uint8)).save(filepath)
    
    @staticmethod
    def get_map_dimensions(map_array: np.ndarray) -> Tuple[int, int]:
        """Get map dimensions (height, width)"""
        return map_array.shape
    
    @staticmethod
    def is_valid_point(map_array: np.ndarray, point: Tuple[int, int]) -> bool:
        """
        Check if a point is valid (inside map bounds and in free space)
        
        Args:
            map_array: Binary map array
            point: (x, y) coordinates
            
        Returns:
            bool: True if point is valid, False otherwise
        """
        x, y = point
        if 0 <= x < map_array.shape[0] and 0 <= y < map_array.shape[1]:
            return map_array[x, y] == 1
        return False
