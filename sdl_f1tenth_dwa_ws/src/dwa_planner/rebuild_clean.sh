#!/bin/bash

# Exit immediately if any command fails
set -e

echo "===== Starting clean Cython rebuild ====="

# Remove any existing Cython-generated files
cd ~/sdl_f1tenth_dwa_ws/src/dwa_planner
echo "Cleaning up old build files..."
rm -rf build/
rm -f dwa_planner/dwa_core.*.so
rm -f dwa_planner/*.c
rm -f dwa_planner/*.cpp

# Create a simplified setup_cython.py file with more explicit type handling
echo "Creating new setup_cython.py file..."
cat > setup_cython.py << 'EOL'
from setuptools import setup, Extension
from Cython.Build import cythonize
import numpy

# DWA Extension
dwa_core_extension = Extension(
    "dwa_planner.dwa_core",
    ["dwa_planner/dwa_core.pyx"],
    include_dirs=[numpy.get_include()],
    language="c"
)

setup(
    ext_modules=cythonize(
        [dwa_core_extension],
        compiler_directives={
            'language_level': 3,
        }
    )
)
EOL

# Build the Cython module
echo "Building Cython module..."
python3 -c "import numpy; print(f'NumPy: {numpy.__version__}')"
python3 -c "import cython; print(f'Cython: {cython.__version__}')"
python3 setup_cython.py build_ext --inplace -v

# Check if the build was successful
if [ -f "dwa_planner/dwa_core.*.so" ] || [ -f "dwa_planner/dwa_core.so" ]; then
    echo "Cython build successful!"
else
    echo "Looking for built module..."
    find . -name "*dwa_core*.so" -type f
fi

# Build the ROS package
echo "Building ROS package..."
cd ~/sdl_f1tenth_dwa_ws
colcon build --symlink-install --packages-select dwa_planner
source install/setup.bash

echo "===== Rebuild complete ====="
