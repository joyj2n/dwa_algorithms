# DWA Planner Package
# This package implements the Dynamic Window Approach for F1TENTH

# Try to import the Cython implementation
try:
    from dwa_planner.dwa_core import dwa_control
    print("Successfully imported Cython DWA implementation")
except ImportError:
    # If Cython module fails, use pure Python implementation
    try:
        from dwa_planner.dwa_pure import dwa_control
        print("Using pure Python DWA implementation")
    except ImportError:
        # Last resort fallback
        import numpy as np
        import math
        
        def dwa_control(x, y, yaw, v, w, global_path, goal_x, goal_y, 
                      laser_ranges, laser_angles, min_range):
            """Very basic fallback implementation"""
            print("WARNING: Using minimal fallback implementation of DWA")
            return 0.5, 0.1  # Simple default v, w