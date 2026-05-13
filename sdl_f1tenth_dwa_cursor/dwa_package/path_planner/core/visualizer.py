#!/usr/bin python3

# 2024 System Dynamics Lab (SDL) at Pusan National University
#
# Professor : Seunghun Baek
# Authors   : Jaewoon Lee (M.S student at SDL), email: jaewoon99@pusan.ac.kr
#             Jaewon Lee  (M.S student at SDL), email: risiowon@pusan.ac.kr

"""Visualization utilities"""

import numpy as np
import matplotlib.pyplot as plt
from typing import Tuple, Optional
from config import PLOT_FIGURE_SIZE, PATH_COLOR, START_COLOR, GOAL_COLOR

class PathVisualizer:
    """Visualize path planning results"""
    
    @staticmethod
    def visualize_path(
        map_array: np.ndarray,
        path: Optional[np.ndarray],
        start: Tuple[int, int],
        goal: Tuple[int, int],
        save_path: Optional[str] = None,
        resolution: float = 0.05,
        origin: Tuple[float, float] = (0, 0)
    ):
        """
        Visualize the map and path if available
        """
        plt.close('all')  # Close all existing windows
        fig, ax = plt.subplots(figsize=PLOT_FIGURE_SIZE)
        
        # Set window position
        try:
            mngr = plt.get_current_fig_manager()
            if hasattr(mngr, 'window'):
                if hasattr(mngr.window, 'move'):
                    mngr.window.move(100, 100)
                elif hasattr(mngr.window, 'SetPosition'):
                    mngr.window.SetPosition((100, 100))
                elif hasattr(mngr.window, 'wm_geometry'):
                    mngr.window.wm_geometry("+100+100")
        except Exception as e:
            print(f"Note: Could not set window position: {e}")
        
        im = ax.imshow(map_array, cmap='gray', interpolation='nearest')
        
        if path is not None and len(path) > 0:
            ax.plot(path[:, 1], path[:, 0], color=PATH_COLOR, linewidth=2, label='Planned Path')
        else:
            ax.set_title('No Valid Path Found', color='red', pad=10)
        
        ax.plot(start[1], start[0], marker='o', color=START_COLOR, 
                markersize=15, label='Start')
        ax.plot(goal[1], goal[0], marker='o', color=GOAL_COLOR, 
                markersize=15, label='Goal')
        
        ax.set_xlabel('X (pixels)')
        ax.set_ylabel('Y (pixels)')
        ax.set_position([0.1, 0.1, 0.8, 0.8])  # [left, bottom, width, height]
        
        height = map_array.shape[0]
        def px_to_world_x(px): return px * resolution + origin[0]
        def world_to_px_x(wx): return (wx - origin[0]) / resolution
        def px_to_world_y(py): return (height - py) * resolution + origin[1]
        def world_to_px_y(wy): return height - (wy - origin[1]) / resolution
        
        ax2 = ax.secondary_xaxis('top', functions=(px_to_world_x, world_to_px_x))
        ax2.set_xlabel('X (meters)')
        ax3 = ax.secondary_yaxis('right', functions=(px_to_world_y, world_to_px_y))
        ax3.set_xlabel('Y (meters)')
        
        ax.grid(True, alpha=0.3)
        ax.legend(loc='upper right')
        
        info_text = f'Map Size: {map_array.shape}\n'
        info_text += f'Resolution: {resolution}m/pixel\n'
        info_text += f'Origin: ({origin[0]:.2f}, {origin[1]:.2f})'
        
        start_world = (
            px_to_world_x(start[1]),  # x
            px_to_world_y(start[0])   # y
        )
        goal_world = (
            px_to_world_x(goal[1]),   # x
            px_to_world_y(goal[0])    # y
        )
        
        info_text += f'\nStart (world): ({start_world[0]:.2f}, {start_world[1]:.2f})'
        info_text += f'\nGoal (world): ({goal_world[0]:.2f}, {goal_world[1]:.2f})'
        
        plt.text(0.02, 0.98, info_text,
                transform=ax.transAxes,
                bbox=dict(facecolor='white', alpha=0.8),
                verticalalignment='top',
                fontsize=8)

        # fig.canvas.mpl_connect('motion_notify_event', lambda event: PathVisualizer.on_mouse_move(event, ax, resolution, origin))
        
        plt.tight_layout()
        
        if save_path:
            plt.savefig(save_path, dpi=300, bbox_inches='tight')
            print(f"Visualization saved to: {save_path}")
            
        plt.draw()
        plt.pause(0.001)
        plt.show()

    @staticmethod
    def on_mouse_move(event, ax, resolution, origin):
        """Handle mouse movement events to display pixel and world coordinates"""
        if event.inaxes != ax:
            return
        
        pixel_x = int(event.xdata)
        pixel_y = int(event.ydata)
        
        world_x = pixel_x * resolution + origin[0]
        world_y = (ax.get_images()[0].get_array().shape[0] - pixel_y) * resolution + origin[1]
        
        ax.set_title(f'Pixel: ({pixel_x}, {pixel_y}), World: ({world_x:.2f}, {world_y:.2f})', color='blue')
        plt.draw()

    def setup_visualization(self, map_array, path, start, goal, resolution=0.1, origin=None, filename=None):
        fig, ax = plt.subplots(figsize=(12, 10))

        ax.imshow(map_array, cmap='gray', origin='lower')
        
        if path is not None and len(path) > 0:
            path_x, path_y = zip(*path)
            ax.plot(path_y, path_x, 'b-', linewidth=2)
        
        ax.plot(start[1], start[0], 'go', markersize=10)
        ax.plot(goal[1], goal[0], 'ro', markersize=10)
        
        ax.set_title(f'A* Path Planning Result')
        
        if filename:
            plt.savefig(filename)
        
        return fig, ax
