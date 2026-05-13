#!/bin/bash

# Exit on error, show commands
set -ex

echo "===== Rebuilding Cython module ====="

# Change to package directory
cd /home/user/sdl_f1tenth_dwa_ws/src/dwa_planner
echo "Working directory: $(pwd)"

# Check Cython version
echo "Checking versions:"
python3 -c "import cython; print(f'Cython version: {cython.__version__}')"
python3 -c "import numpy; print(f'NumPy version: {numpy.__version__}')"

# Clean previous build files
echo "Removing old build files:"
rm -rf build/
rm -f dwa_planner/dwa_core.*.so
rm -f dwa_planner/*.c

# Compile Cython module
echo "Compiling Cython module:"
python3 setup_cython.py build_ext --inplace

# Check compiled files
echo "Checking compiled files:"
find . -name "dwa_core*.so" -type f -ls

# Build ROS package
echo "Building ROS package:"
cd /home/user/sdl_f1tenth_dwa_ws
colcon build --symlink-install --packages-select dwa_planner

echo "===== Build complete ====="