#!/usr/bin python3

# 2024 System Dynamics Lab (SDL) at Pusan National University
#
# Professor : Seunghun Baek
# Authors   : Jaewoon Lee (M.S student at SDL), email: jaewoon99@pusan.ac.kr
#             Jaewon Lee  (M.S student at SDL), email: risiowon@pusan.ac.kr

"""Base class for path planners"""

from abc import ABC, abstractmethod
import numpy as np
from typing import Tuple, List, Optional

class PathPlanner(ABC):
    """Abstract base class for all path planning algorithms"""
    
    def __init__(self, map_array: np.ndarray):
        self.map = map_array
        self.height, self.width = map_array.shape
    
    @abstractmethod
    def plan(self, start: Tuple[int, int], goal: Tuple[int, int]) -> Optional[np.ndarray]:
        """Plan a path from start to goal"""
        pass
    
    def is_valid_point(self, point: Tuple[int, int]) -> bool:
        """Check if a point is valid (inside map bounds and collision-free)"""
        x, y = point
        if 0 <= x < self.height and 0 <= y < self.width:
            return self.map[x, y] == 1
        return False
