#!/usr/bin/env python3

# DWA algorithm package
# This package provides Dynamic Window Approach implementation for F1TENTH

# Import from Python implementation if Cython module not available
try:
    # Try to import Cython DWA implementation
    from .dwa_core import DWAController
    USE_CYTHON = True
    print("Using Cython DWA implementation")
except ImportError:
    # Fall back to Python implementation
    from .dwa_fallback import DWAController
    USE_CYTHON = False
    print("WARNING: Using Python DWA implementation (slower)")

# Import optimized real-time implementation for Jetson
try:
    from .realtime_dwa import F1TENTHRealtimeDWA
    from .bitmap_collision import BitmapCollisionChecker
    USE_REALTIME_DWA = True
    print("Real-time optimized DWA available")
except ImportError as e:
    USE_REALTIME_DWA = False
    print(f"WARNING: Real-time optimized DWA not available: {e}")

# Export available implementations
__all__ = ['DWAController']
if USE_REALTIME_DWA:
    __all__ += ['F1TENTHRealtimeDWA', 'BitmapCollisionChecker'] 