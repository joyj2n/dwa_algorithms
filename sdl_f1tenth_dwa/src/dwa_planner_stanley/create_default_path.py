#!/usr/bin/env python3

import numpy as np
import os

def main():
    # Create a circular path
    num_points = 100
    radius = 5.0
    
    # Generate points for a circle
    path = np.zeros((num_points, 3))
    for i in range(num_points):
        angle = i * 2 * np.pi / num_points
        path[i, 0] = radius * np.cos(angle)  # x
        path[i, 1] = radius * np.sin(angle)  # y
        path[i, 2] = angle + np.pi/2  # yaw (tangent to circle)
    
    # Ensure paths directory exists
    os.makedirs('dwa_planner_stanley/paths', exist_ok=True)
    
    # Save the path
    np.save('dwa_planner_stanley/paths/default.npy', path)
    print(f"Created default path with {num_points} points")

if __name__ == "__main__":
    main() 