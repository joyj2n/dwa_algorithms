# DWA Planner with Stanley Controller for F1TENTH

This ROS2 package implements a path following solution for F1TENTH autonomous racing cars, combining the Dynamic Window Approach (DWA) for local planning with Stanley controller for path tracking.

## Features

- **High-performance DWA Implementation**: Core algorithm optimized with Cython for improved performance
- **Stanley Controller**: Pure-pursuit based path tracking
- **RViz2 Visualization**: Visualizes global path, vehicle, trajectory, and candidate trajectories
- **YAML Configuration**: Easy parameter tuning via YAML files
- **Fallback Pure Python Implementation**: Works even if Cython compilation fails

## Installation

### Prerequisites

- ROS2 (tested on Foxy and Humble)
- Python 3.8+
- NumPy
- SciPy
- Cython (optional, for performance improvements)

### Building the Package

```bash
# Clone the repository to your ROS2 workspace src directory
cd ~/ros2_ws/src
git clone https://github.com/yourusername/dwa_planner_stanley.git

# Install dependencies
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y

# Build the package
colcon build --packages-select dwa_planner_stanley

# Source the workspace
source ~/ros2_ws/install/setup.bash
```

## Usage

### Generating Sample Paths

The package includes a script to generate sample paths:

```bash
python3 ~/ros2_ws/src/dwa_planner_stanley/dwa_planner_stanley/generate_sample_path.py
```

This will create several path files in the `paths` directory:
- `default.npy`: Default circular path
- `circle.npy`: Circular path
- `oval.npy`: Oval path
- `figure_eight.npy`: Figure-eight path

### Running the Main Node

Launch the DWA Stanley node with visualization:

```bash
ros2 launch dwa_planner_stanley dwa_stanley.launch.py
```

To specify a different path file:

```bash
ros2 launch dwa_planner_stanley dwa_stanley.launch.py path_file:=oval.npy
```

### Running Only Visualization

If you want to run only the visualization node:

```bash
ros2 launch dwa_planner_stanley rviz2_visualization.launch.py
```

## Configuration

The parameters for DWA and Stanley are configured in YAML files:

- `config/dwa_config.yaml`: Parameters for the DWA algorithm
- `config/stanley_config.yaml`: Parameters for the Stanley controller

## Architecture

### Nodes

- **dwa_stanley_node**: Main node implementing DWA planning and Stanley control
- **visualization_node**: Handles RViz2 visualizations

### Topics

- `/global_path`: Global reference path
- `/trajectory`: Planned trajectory
- `/candidate_trajectories`: All candidate trajectories evaluated by DWA
- `/odom`: Odometry input
- `/cmd_vel`: Command velocity output
- `/visualization/vehicle`: Vehicle marker
- `/visualization/goal`: Goal point marker
- `/visualization/path`: Path marker
- `/visualization/trajectory`: Trajectory marker

## Performance Optimization

The core DWA algorithm is implemented in Cython for improved performance. The package will automatically use the Cython version if available, otherwise it will fall back to the pure Python implementation.

## License

MIT License

## Authors

- Your Name
- Contributors

## Acknowledgments

- F1TENTH Autonomous Racing Community
- The original DWA and Stanley controller papers 