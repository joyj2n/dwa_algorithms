#!/usr/bin/env python3

import os
import numpy as np
import matplotlib.pyplot as plt

def generate_simple_circular_path(radius=5.0, num_points=100):
    """
    Generate a simple circular path
    
    Args:
        radius (float): Circle radius
        num_points (int): Number of points
    
    Returns:
        np.ndarray: Path points with shape (N, 3) [x, y, yaw]
    """
    # Generate angles
    angles = np.linspace(0, 2*np.pi, num_points, endpoint=False)
    
    # Generate x, y coordinates
    x = radius * np.cos(angles)
    y = radius * np.sin(angles)
    
    # Calculate heading angles (tangent to circle)
    # For a circle, heading is perpendicular to radius vector
    yaw = angles + np.pi/2
    
    # Normalize angles to [-pi, pi]
    yaw = np.mod(yaw + np.pi, 2*np.pi) - np.pi
    
    # Combine into path
    path = np.column_stack((x, y, yaw))
    
    return path

def generate_figure_eight_path(width=10.0, height=5.0, num_points=100):
    """
    Generate a figure-eight path
    
    Args:
        width (float): Width of the figure eight
        height (float): Height of the figure eight
        num_points (int): Number of points
    
    Returns:
        np.ndarray: Path points with shape (N, 3) [x, y, yaw]
    """
    # Generate parameter t
    t = np.linspace(0, 2*np.pi, num_points, endpoint=False)
    
    # Figure eight parametric equations
    x = width/2 * np.sin(t)
    y = height/2 * np.sin(2*t)
    
    # Calculate heading angles (tangent to curve)
    # For parametric curves, heading is atan2(dy/dt, dx/dt)
    dx_dt = width/2 * np.cos(t)
    dy_dt = height/2 * 2 * np.cos(2*t)
    yaw = np.arctan2(dy_dt, dx_dt)
    
    # Combine into path
    path = np.column_stack((x, y, yaw))
    
    return path

def generate_oval_path(width=10.0, height=5.0, num_points=100):
    """
    Generate an oval (ellipse) path
    
    Args:
        width (float): Width of the oval
        height (float): Height of the oval
        num_points (int): Number of points
    
    Returns:
        np.ndarray: Path points with shape (N, 3) [x, y, yaw]
    """
    # Generate parameter t
    t = np.linspace(0, 2*np.pi, num_points, endpoint=False)
    
    # Ellipse parametric equations
    x = width/2 * np.cos(t)
    y = height/2 * np.sin(t)
    
    # Calculate heading angles (tangent to ellipse)
    # For parametric curves, heading is atan2(dy/dt, dx/dt)
    dx_dt = -width/2 * np.sin(t)
    dy_dt = height/2 * np.cos(t)
    yaw = np.arctan2(dy_dt, dx_dt)
    
    # Combine into path
    path = np.column_stack((x, y, yaw))
    
    return path

def save_path(path, filename):
    """
    Save path to a numpy file
    
    Args:
        path (np.ndarray): Path to save
        filename (str): Filename
    """
    # Create directory if it doesn't exist
    os.makedirs(os.path.dirname(filename), exist_ok=True)
    
    # Save path
    np.save(filename, path)
    print(f"Saved path to {filename}")

def plot_path(path, title="Path"):
    """
    Plot path for visualization
    
    Args:
        path (np.ndarray): Path to plot
        title (str): Plot title
    """
    plt.figure(figsize=(10, 8))
    
    # Plot path
    plt.plot(path[:, 0], path[:, 1], 'b-', linewidth=2)
    
    # Plot start and end points
    plt.plot(path[0, 0], path[0, 1], 'go', markersize=10, label='Start')
    plt.plot(path[-1, 0], path[-1, 1], 'ro', markersize=10, label='End')
    
    # Plot direction arrows
    arrow_step = max(1, len(path) // 20)  # Show ~20 arrows
    for i in range(0, len(path), arrow_step):
        plt.arrow(path[i, 0], path[i, 1], 
                  0.5*np.cos(path[i, 2]), 0.5*np.sin(path[i, 2]),
                  head_width=0.2, head_length=0.3, fc='green', ec='green')
    
    plt.axis('equal')
    plt.grid(True)
    plt.title(title)
    plt.xlabel('X [m]')
    plt.ylabel('Y [m]')
    plt.legend()
    plt.show()

def main():
    # Get package directory
    package_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    
    # Create paths directory
    paths_dir = os.path.join(package_dir, 'dwa_planner_stanley', 'paths')
    os.makedirs(paths_dir, exist_ok=True)
    
    # Generate and save circular path
    circle_path = generate_simple_circular_path(radius=5.0, num_points=100)
    circle_filename = os.path.join(paths_dir, 'circle.npy')
    save_path(circle_path, circle_filename)
    
    # Generate and save figure eight path
    figure_eight_path = generate_figure_eight_path(width=10.0, height=5.0, num_points=100)
    figure_eight_filename = os.path.join(paths_dir, 'figure_eight.npy')
    save_path(figure_eight_path, figure_eight_filename)
    
    # Generate and save oval path
    oval_path = generate_oval_path(width=10.0, height=5.0, num_points=100)
    oval_filename = os.path.join(paths_dir, 'oval.npy')
    save_path(oval_path, oval_filename)
    
    # Generate default path (use the circle)
    default_filename = os.path.join(paths_dir, 'default.npy')
    save_path(circle_path, default_filename)
    
    # Plot paths
    plot_path(circle_path, "Circular Path")
    plot_path(figure_eight_path, "Figure Eight Path")
    plot_path(oval_path, "Oval Path")

if __name__ == "__main__":
    main() 