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
Bitmap-based collision detection highly optimized for F1TENTH with Jetson Orin Nano.
Uses bit operations to reduce memory usage and improve speed.
"""

import numpy as np
import time
import threading
import traceback
from numba import njit, prange, jit
try:
    import cupy as cp
    HAS_CUPY = True
except ImportError:
    HAS_CUPY = False
    print("CuPy not available. Using CPU-only implementation.")


# ------------------------------------------------------------------------------
# Fast Bitmap Grid Implementation with Numba acceleration
# ------------------------------------------------------------------------------

@njit(cache=True)
def create_bitmap_grid(laser_scan, angle_min, angle_increment, grid_size=0.05, width=400, height=400, max_range=5.0):
    """
    Convert laser scan to bitmap grid where 1 bit represents a cell
    
    Args:
        laser_scan: Array of laser distances
        angle_min: Starting angle of scan (radians)
        angle_increment: Angle between scan points (radians)
        grid_size: Size of grid cells (meters)
        width: Width of grid (cells)
        height: Height of grid (cells)
        max_range: Maximum valid laser range (meters)
        
    Returns:
        bitmap: 1D array where each bit represents occupied/free
        stride: Number of bytes per row in bitmap
    """
    # Bitmap packing (8 cells per byte)
    stride = (width + 7) // 8
    bitmap = np.zeros(stride * height, dtype=np.uint8)
    
    # Grid origin (center of grid)
    origin_x = width * grid_size / 2
    origin_y = height * grid_size / 2
    
    # Inflation size for vehicle dimensions (15cm safety radius)
    inflate = max(1, int(0.15 / grid_size))
    
    # Process laser scan
    for i in range(len(laser_scan)):
        # Skip invalid measurements
        if not np.isfinite(laser_scan[i]) or laser_scan[i] <= 0 or laser_scan[i] > max_range:
            continue
            
        # Polar to Cartesian conversion
        angle = angle_min + i * angle_increment
        x = laser_scan[i] * np.cos(angle)
        y = laser_scan[i] * np.sin(angle)
        
        # Convert to grid coordinates
        grid_x = int((x + origin_x) / grid_size)
        grid_y = int((y + origin_y) / grid_size)
        
        # Check bounds
        if 0 <= grid_x < width and 0 <= grid_y < height:
            # Mark obstacle and inflate for safety
            for dy in range(-inflate, inflate+1):
                ny = grid_y + dy
                if 0 <= ny < height:
                    for dx in range(-inflate, inflate+1):
                        nx = grid_x + dx
                        if 0 <= nx < width:
                            # Set bit (byte_index = row_start + column_byte, bit_pos = column % 8)
                            byte_idx = ny * stride + (nx >> 3)  # nx >> 3 is equivalent to nx // 8
                            bit_pos = nx & 7  # nx & 7 is equivalent to nx % 8
                            bitmap[byte_idx] |= (1 << bit_pos)
    
    return bitmap, stride

@njit(cache=True)
def check_trajectory_collision(bitmap, stride, trajectory, grid_size=0.05, width=400, height=400):
    """
    Check if trajectory collides with any obstacles in bitmap
    
    Args:
        bitmap: Bitmap representing obstacles
        stride: Bytes per row in bitmap
        trajectory: Nx4 array of trajectory points [x, y, yaw, v]
        grid_size: Size of grid cells (meters)
        width: Width of grid (cells)
        height: Height of grid (cells)
        
    Returns:
        bool: True if collision detected, False otherwise
    """
    # Grid origin
    origin_x = width * grid_size / 2
    origin_y = height * grid_size / 2
    
    # Check only key points to save computation (start, middle, end)
    if len(trajectory) >= 3:
        indices = [0, len(trajectory)//2, len(trajectory)-1]
    else:
        indices = range(len(trajectory))
    
    for idx in indices:
        x, y = trajectory[idx, 0], trajectory[idx, 1]
        
        # Convert to grid coordinates
        grid_x = int((x + origin_x) / grid_size)
        grid_y = int((y + origin_y) / grid_size)
        
        # Check bounds
        if grid_x < 0 or grid_x >= width or grid_y < 0 or grid_y >= height:
            return True  # Out of bounds is collision
        
        # Check collision in bitmap
        byte_idx = grid_y * stride + (grid_x >> 3)
        bit_pos = grid_x & 7
        
        # If bit is set, there's a collision
        if (bitmap[byte_idx] & (1 << bit_pos)) != 0:
            return True
    
    return False  # No collision

@njit(cache=True, parallel=True)
def batch_check_trajectories(bitmap, stride, trajectories, grid_size=0.05, width=400, height=400):
    """
    Check collisions for multiple trajectories in parallel
    
    Args:
        bitmap: Bitmap representing obstacles
        stride: Bytes per row in bitmap
        trajectories: Array of trajectories
        grid_size: Size of grid cells (meters)
        width: Width of grid (cells)
        height: Height of grid (cells)
        
    Returns:
        results: Array of results [min_dist (placeholder), collision_flag]
    """
    n_trajectories = trajectories.shape[0]
    results = np.zeros((n_trajectories, 2), dtype=np.float32)
    
    # Process each trajectory in parallel
    for i in prange(n_trajectories):
        # Check collision
        collision = check_trajectory_collision(
            bitmap, stride, trajectories[i], grid_size, width, height)
        
        # Store results (min_dist is used in other implementations but simplified here)
        results[i, 0] = 0.0 if collision else 999.0  # Placeholder for min_dist
        results[i, 1] = 1.0 if collision else 0.0    # Collision flag
    
    return results


# ------------------------------------------------------------------------------
# Real-time DWA collision checker with performance monitoring
# ------------------------------------------------------------------------------

class BitmapCollisionChecker:
    """
    High-performance bitmap-based collision checker for DWA algorithm
    """
    def __init__(self, grid_size=0.05, width=400, height=400):
        """
        Initialize collision checker
        
        Args:
            grid_size: Size of grid cells (meters)
            width: Width of grid (cells)
            height: Height of grid (cells)
        """
        # Grid parameters
        self.grid_size = grid_size
        self.grid_width = width
        self.grid_height = height
        
        # Bitmap parameters
        self.stride = (width + 7) // 8
        self.bitmap = np.zeros(self.stride * height, dtype=np.uint8)
        
        # Performance tracking
        self.update_times = []  # Time to update bitmap
        self.check_times = []   # Time to check collisions
        
        # Threading for async processing
        self.lock = threading.Lock()
        
        # Status
        self.initialized = False
        self.last_update_time = 0
    
    def update_from_laserscan(self, scan, angle_min, angle_increment):
        """
        Update bitmap from laser scan data
        
        Args:
            scan: LaserScan ranges
            angle_min: Start angle of scan
            angle_increment: Angle between scan points
            
        Returns:
            float: Time taken to update (seconds)
        """
        start_time = time.time()
        
        try:
            with self.lock:
                # Convert laser scan to bitmap
                bitmap, stride = create_bitmap_grid(
                    np.array(scan, dtype=np.float32),
                    angle_min, 
                    angle_increment,
                    self.grid_size,
                    self.grid_width, 
                    self.grid_height
                )
                self.bitmap = bitmap
                self.stride = stride
                self.initialized = True
                self.last_update_time = time.time()
                
                # Track update time
                elapsed = time.time() - start_time
                self.update_times.append(elapsed)
                if len(self.update_times) > 20:
                    self.update_times.pop(0)
                    
                return elapsed
        except Exception as e:
            print(f"Error updating bitmap: {e}")
            traceback.print_exc()
            return 999.0  # Signal error
    
    def check_trajectory(self, trajectory):
        """
        Check if a single trajectory collides with obstacles
        
        Args:
            trajectory: Nx4 array of trajectory points [x, y, yaw, v]
            
        Returns:
            bool: True if collision detected, False otherwise
        """
        if not self.initialized:
            return False  # Default safe if not initialized
        
        start_time = time.time()
        
        try:
            with self.lock:
                # Check collision
                collision = check_trajectory_collision(
                    self.bitmap,
                    self.stride,
                    trajectory,
                    self.grid_size,
                    self.grid_width,
                    self.grid_height
                )
                
                # Track check time
                elapsed = time.time() - start_time
                self.check_times.append(elapsed)
                if len(self.check_times) > 50:
                    self.check_times.pop(0)
                
                return collision
        except Exception as e:
            print(f"Error checking trajectory: {e}")
            return True  # Default to safe behavior on error
    
    def check_trajectories_batch(self, trajectories):
        """
        Check multiple trajectories for collisions in parallel
        
        Args:
            trajectories: Array of trajectories
            
        Returns:
            results: Array with collision results
            elapsed: Time taken for check
        """
        if not self.initialized:
            # Return safe defaults if not initialized
            results = np.zeros((trajectories.shape[0], 2), dtype=np.float32)
            return results, 0.0
        
        start_time = time.time()
        
        try:
            with self.lock:
                # Batch check collisions
                results = batch_check_trajectories(
                    self.bitmap,
                    self.stride,
                    trajectories,
                    self.grid_size,
                    self.grid_width,
                    self.grid_height
                )
                
                # Track check time
                elapsed = time.time() - start_time
                self.check_times.append(elapsed)
                if len(self.check_times) > 50:
                    self.check_times.pop(0)
                
                return results, elapsed
        except Exception as e:
            print(f"Error in batch trajectory check: {e}")
            # Return safe defaults on error
            results = np.zeros((trajectories.shape[0], 2), dtype=np.float32)
            results[:, 1] = 1.0  # Mark all as collisions to be safe
            return results, 999.0
    
    def get_performance_stats(self):
        """Get performance statistics"""
        stats = {
            "update_avg_ms": 1000 * np.mean(self.update_times) if self.update_times else 0,
            "check_avg_ms": 1000 * np.mean(self.check_times) if self.check_times else 0,
            "update_count": len(self.update_times),
            "check_count": len(self.check_times),
            "last_update_time": self.last_update_time
        }
        return stats
    
    def is_fresh(self, max_age_seconds=0.5):
        """Check if bitmap is fresh enough"""
        return self.initialized and (time.time() - self.last_update_time) < max_age_seconds


# ------------------------------------------------------------------------------
# Main function for testing
# ------------------------------------------------------------------------------

def test_bitmap_collision():
    """Test the bitmap collision checker"""
    # Simulate laser scan
    scan_size = 720
    scan = np.ones(scan_size) * 10.0  # 10m range
    
    # Add some obstacles
    scan[100:120] = 1.0  # Obstacle at 1m
    scan[300:320] = 2.0  # Obstacle at 2m
    scan[500:520] = 1.5  # Obstacle at 1.5m
    
    angle_min = -np.pi
    angle_increment = 2 * np.pi / scan_size
    
    # Create checker
    checker = BitmapCollisionChecker(grid_size=0.05, width=400, height=400)
    
    # Update bitmap
    update_time = checker.update_from_laserscan(scan, angle_min, angle_increment)
    print(f"Bitmap update time: {update_time*1000:.2f}ms")
    
    # Create test trajectory
    trajectory = np.zeros((10, 4))
    for i in range(10):
        trajectory[i, 0] = i * 0.1  # x
        trajectory[i, 1] = 0.0      # y
        trajectory[i, 2] = 0.0      # yaw
        trajectory[i, 3] = 1.0      # v
    
    # Check collision
    collision = checker.check_trajectory(trajectory)
    print(f"Trajectory collision: {collision}")
    
    # Test batch checking
    trajectories = np.zeros((100, 10, 4))
    for i in range(100):
        angle = i / 50.0 * np.pi
        for j in range(10):
            trajectories[i, j, 0] = j * 0.1 * np.cos(angle)  # x
            trajectories[i, j, 1] = j * 0.1 * np.sin(angle)  # y
            trajectories[i, j, 2] = angle                    # yaw
            trajectories[i, j, 3] = 1.0                      # v
    
    results, check_time = checker.check_trajectories_batch(trajectories)
    print(f"Batch check time: {check_time*1000:.2f}ms")
    print(f"Collision count: {np.sum(results[:,1])}/{len(results)}")
    
    # Performance stats
    stats = checker.get_performance_stats()
    print(f"Performance stats: {stats}")


if __name__ == "__main__":
    test_bitmap_collision() 