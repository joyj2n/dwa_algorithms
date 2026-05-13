#!/usr/bin python3

# 2024 System Dynamics Lab (SDL) at Pusan National University
#
# Professor : Seunghun Baek
# Authors   : Jaewoon Lee (M.S student at SDL), email: jaewoon99@pusan.ac.kr
#             Jaewon Lee  (M.S student at SDL), email: risiowon@pusan.ac.kr

"""Coordinate transformation utilities"""

import numpy as np
from typing import Tuple
import yaml
import os
from PIL import Image

class CoordinateTransformer:
    def __init__(self, yaml_path: str):
        """Initialize coordinate transformer from yaml and pgm files.
        
        Args:
            yaml_path: Path to yaml file
        """
        # Load yaml file
        with open(yaml_path, 'r') as f:
            yaml_info = yaml.safe_load(f)
        
        # Extract necessary information from yaml
        self.resolution = yaml_info.get('resolution', 0.055)
        origin = yaml_info.get('origin', [0, 0, 0])
        self.origin_x = origin[0]
        self.origin_y = origin[1]
        
        # Read height information from pgm file
        pgm_path = os.path.join(os.path.dirname(yaml_path), yaml_info['image'])
        self.height = np.array(Image.open(pgm_path)).shape[0]
        
        print(f"\nTransformer initialized:")
        print(f"Resolution: {self.resolution} m/pixel")
        print(f"Origin: x={self.origin_x}, y={self.origin_y}")
        print(f"Map height: {self.height} pixels")

        # Define coordinate transformation functions
        self.px_to_world_x = lambda px: px * self.resolution + self.origin_x
        self.world_to_px_x = lambda wx: int((wx - self.origin_x) / self.resolution)
        self.px_to_world_y = lambda py: (self.height - py) * self.resolution + self.origin_y
        self.world_to_px_y = lambda wy: int(self.height - (wy - self.origin_y) / self.resolution)
        # self.world_to_px_y2 = lambda wy: int((wy - self.origin_y) / self.resolution)

    def world_to_map(self, wx: float, wy: float) -> Tuple[int, int]:
        """Convert world coordinates to pixel coordinates"""
        px = self.world_to_px_x(wx)
        py = self.world_to_px_y(wy)
        return (py, px)  # Return as (row, col) for image coordinates

    def map_to_world(self, row: int, col: int) -> Tuple[float, float]:
        """Convert pixel coordinates to world coordinates"""
        wx = self.px_to_world_x(col)
        wy = self.px_to_world_y(row)
        return (wx, wy)
