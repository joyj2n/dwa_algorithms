# F1TENTH DWA Controller

This package provides a Dynamic Window Approach (DWA) controller for F1TENTH vehicles, integrated with a Stanley controller for path tracking. The implementation focuses on high performance for real-time operation on F1TENTH platforms, with performance-critical components implemented in Cython.

## Features

- Dynamic Window Approach (DWA) for local obstacle avoidance
- Stanley controller for path tracking
- RViz2 visualization for candidate and best trajectories
- Configurable parameters through YAML files
- Performance-critical components implemented in Cython
- Suitable for educational purposes with clear visualization

## Installation

### Prerequisites

- ROS 2 (Humble or newer)
- F1TENTH vehicle setup or simulation
- Python 3.8+
- Numpy, Scipy
- Cython

### Building from source

```bash
# Create a workspace (if you don't have one)
mkdir -p ~/f1tenth_ws/src
cd ~/f1tenth_ws/src

# Clone the repository
git clone https://github.com/your-username/f1tenth_dwa_package.git

# Install dependencies
cd ..
sudo apt-get update
sudo apt-get install -y python3-pip
pip3 install cython numpy scipy matplotlib

# Build the package
colcon build --packages-select f1tenth_dwa_package

# Source the setup file
source install/setup.bash
```

## Usage

The package provides two main executables:
- `dwa_stanley_controller`: Runs the DWA and Stanley controller nodes
- `rviz2_visualization`: Launches RViz2 with a configuration for visualizing trajectories

### Running the controller

```bash
# Launch both the controller and visualization
ros2 launch f1tenth_dwa_package launch_dwa_stanley.py
```

### Running components separately

```bash
# Run just the controller
ros2 run f1tenth_dwa_package dwa_stanley_controller

# Run just the visualization
ros2 run f1tenth_dwa_package rviz2_visualization
```

### Configuration

All parameters for DWA and Stanley controllers can be configured in:
- `config/dwa_params.yaml`: Parameters for the DWA controller
- `config/stanley_params.yaml`: Parameters for the Stanley controller

### Global Path

By default, the controller loads a global path from `track_center.npy` in the data directory. You can specify a different path file using the `global_path_file` parameter.

Example paths are provided in the `data` directory:
- `circular_path.npy`: A simple circular path
- `figure_eight_path.npy`: A figure-eight path
- `oval_path.npy`: An oval/elliptical path

You can create your own path using the provided script:
```bash
python3 f1tenth_dwa_package/data/create_example_path.py
```

## ROS 2 Interface

### Subscribed Topics

- `/scan` (sensor_msgs/LaserScan): LiDAR scan for obstacle detection
- `/odom` (nav_msgs/Odometry): Vehicle odometry

### Published Topics

- `/drive` (ackermann_msgs/AckermannDriveStamped): Control commands for the vehicle
- `/global_path` (nav_msgs/Path): Visualization of the global path
- `/dwa/candidates` (visualization_msgs/MarkerArray): Candidate trajectories from DWA
- `/dwa/best_trajectory` (visualization_msgs/Marker): Best trajectory selected by DWA

## License

MIT License 