#!/usr/bin/env python3

"""
Script to create an example global path for testing
"""

import numpy as np
import os
import matplotlib.pyplot as plt


def create_circular_path(radius=5.0, num_points=100):
    """Create a circular path with given radius"""
    theta = np.linspace(0, 2*np.pi, num_points)
    x = radius * np.cos(theta)
    y = radius * np.sin(theta)
    return np.column_stack((x, y))


def create_figure_eight_path(a=5.0, b=3.0, num_points=200):
    """Create a figure-eight path with parameters a and b"""
    theta = np.linspace(0, 2*np.pi, num_points)
    x = a * np.sin(theta)
    y = b * np.sin(theta) * np.cos(theta)
    return np.column_stack((x, y))


def create_oval_path(a=6.0, b=4.0, num_points=150):
    """Create an oval/elliptical path with semi-major axis a and semi-minor axis b"""
    theta = np.linspace(0, 2*np.pi, num_points)
    x = a * np.cos(theta)
    y = b * np.sin(theta)
    return np.column_stack((x, y))


def save_path(path, filename):
    """Save path to file"""
    np.save(filename, path)
    print(f"Saved path with {len(path)} points to {filename}")


def plot_path(path, filename=None):
    """Plot path and optionally save figure"""
    plt.figure(figsize=(10, 8))
    plt.plot(path[:, 0], path[:, 1], 'b-')
    plt.grid(True)
    plt.axis('equal')
    plt.title(f'Global Path ({len(path)} points)')
    plt.xlabel('X (m)')
    plt.ylabel('Y (m)')
    
    if filename:
        plt.savefig(filename)
        print(f"Saved plot to {filename}")
    
    plt.show()


if __name__ == "__main__":
    # Create data directory if it doesn't exist
    script_dir = os.path.dirname(os.path.abspath(__file__))
    
    # Create and save different paths
    # Circular path
    circular_path = create_circular_path(radius=5.0, num_points=100)
    save_path(circular_path, os.path.join(script_dir, 'circular_path.npy'))
    plot_path(circular_path, os.path.join(script_dir, 'circular_path.png'))
    
    # Figure-eight path
    figure_eight_path = create_figure_eight_path(a=5.0, b=3.0, num_points=200)
    save_path(figure_eight_path, os.path.join(script_dir, 'figure_eight_path.npy'))
    plot_path(figure_eight_path, os.path.join(script_dir, 'figure_eight_path.png'))
    
    # Oval path
    oval_path = create_oval_path(a=6.0, b=4.0, num_points=150)
    save_path(oval_path, os.path.join(script_dir, 'oval_path.npy'))
    plot_path(oval_path, os.path.join(script_dir, 'oval_path.png'))
    
    # Save default path as track_center.npy
    default_path = oval_path  # Use oval as default
    save_path(default_path, os.path.join(script_dir, 'track_center.npy'))
    
    print("All example paths created successfully!") 