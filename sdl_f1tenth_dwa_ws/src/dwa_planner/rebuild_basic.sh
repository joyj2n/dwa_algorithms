#!/bin/bash

# Exit immediately if any command fails
set -e 

echo "===== Starting basic Cython rebuild ====="

# Create needed directories if they don't exist
cd ~/sdl_f1tenth_dwa_ws
mkdir -p install/lib/dwa_planner
mkdir -p install/dwa_planner/lib/dwa_planner

# Remove any existing Cython-generated files
cd ~/sdl_f1tenth_dwa_ws/src/dwa_planner
echo "Cleaning up old build files..."
rm -rf build/
rm -f dwa_planner/dwa_core.*.so
rm -f dwa_planner/*.c
rm -f dwa_planner/*.cpp

# Build the simplified Cython module
echo "Building Cython module with basic approach..."
python3 setup_basic.py build_ext --inplace -v

# Check if the build was successful
echo "Looking for built module..."
find . -name "*dwa_core*.so" -type f -ls

# Make sure module is in the right place
echo "Copying module to lib directories..."
cp dwa_planner/dwa_core*.so ~/sdl_f1tenth_dwa_ws/install/dwa_planner/lib/python3.8/site-packages/dwa_planner/ 2>/dev/null || true
cp dwa_planner/dwa_core*.so ~/sdl_f1tenth_dwa_ws/install/lib/python3.8/site-packages/dwa_planner/ 2>/dev/null || true

# Build the ROS package
echo "Building ROS package..."
cd ~/sdl_f1tenth_dwa_ws
colcon build --symlink-install --packages-select dwa_planner

echo "Setting up environment..."
source install/setup.bash

echo "===== Rebuild complete ====="
