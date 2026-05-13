#!/bin/bash

# Exit on error
set -e

echo "===== Building DWA planner with pure Python implementation ====="

# Go to package directory
cd ~/sdl_f1tenth_dwa_ws/src/dwa_planner

# Clean up any existing build files
echo "Cleaning up old files..."
rm -rf build/
rm -f dwa_planner/dwa_core.*.so
rm -f dwa_planner/*.c
rm -f dwa_planner/*.cpp

# Make sure Python implementeation is included
echo "Checking Python implementation..."
if [ ! -f "dwa_planner/dwa_pure.py" ]; then
    echo "ERROR: dwa_pure.py is missing!"
    exit 1
fi

# Build the ROS package (without trying to use Cython)
echo "Building ROS package with Python implementation..."
cd ~/sdl_f1tenth_dwa_ws

echo "Running colcon build..."
colcon build --symlink-install --packages-select dwa_planner

echo "Setting up environment..."
source ~/sdl_f1tenth_dwa_ws/install/setup.bash

echo "===== Build complete ====="
echo "The package should now use the pure Python implementation."