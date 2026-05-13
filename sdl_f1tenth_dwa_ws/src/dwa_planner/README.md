# DWA Planner with Stanley Controller for F1TENTH

This ROS2 package implements a local path planner using the Dynamic Window Approach (DWA) algorithm combined with the Stanley Controller for path tracking in F1TENTH autonomous racing.

## Features

- Dynamic Window Approach (DWA) for local path planning
- Stanley Controller for path tracking/steering control
- High-performance implementation with Cython
- Configurable parameters
- Visualization of trajectories, paths, and goals
- Support for pre-generated global paths in NumPy format

## Requirements

- ROS2 Foxy
- Python 3.8+
- NumPy
- Cython

## Installation

1. Clone this repository into your ROS2 workspace:

```bash
cd ~/sdl_f1tenth_dwa_ws/src
```

2. Build the Cython module:

```bash
cd dwa_planner
pip3 install -e . --user
```

3. Build the ROS2 package:

```bash
cd ~/sdl_f1tenth_dwa_ws
colcon build --symlink-install --packages-select dwa_planner
source install/setup.bash
```

## Usage

1. Launch the planner:

```bash
ros2 launch dwa_planner dwa_planner.py
```

2. You can customize the behavior using launch arguments:

```bash
ros2 launch dwa_planner dwa_planner.py max_speed:=3.0 stanley_k_gain:=1.5 global_path_file:='my_path.npy'
```

3. To switch between Cython and Python implementations of DWA (for educational purposes):

```bash
# Use Python implementation
ros2 launch dwa_planner dwa_planner.py use_cython_dwa:=false

# Use Cython implementation (default - faster)
ros2 launch dwa_planner dwa_planner.py use_cython_dwa:=true
```

## Configuration

The package offers several parameters that can be configured through the launch file:

| Parameter | Description | Default |
|-----------|-------------|---------|
| `global_path_file` | Global path file (npy format) | `global_path.npy` |
| `max_speed` | Maximum speed (m/s) | `5.0` |
| `min_speed` | Minimum speed (m/s) | `0.0` |
| `max_accel` | Maximum acceleration (m/s²) | `5.0` |
| `max_dyaw_rate` | Maximum yaw rate (rad/s) | `2.0` |
| `max_delta` | Maximum steering angle (rad) | `0.6` |
| `stanley_k_gain` | Stanley controller gain | `1.0` |
| `controller_freq` | Controller frequency (Hz) | `10.0` |
| `heading_cost_gain` | DWA heading cost weight | `0.8` |
| `velocity_cost_gain` | DWA velocity cost weight | `0.3` |
| `obstacle_cost_gain` | DWA obstacle cost weight | `1.5` |
| `path_cost_gain` | DWA path cost weight | `0.8` |
| `use_cython_dwa` | Whether to use Cython DWA implementation | `true` |

## Creating Custom Paths

You can create custom global paths as NumPy arrays and save them in `.npy` format. The path should be a 2D array of shape `(n, 2)` where each row contains `[x, y]` coordinates.

Example:
```python
import numpy as np

# Create a figure-eight path
t = np.linspace(0, 2*np.pi, 200)
x = 3.0 * np.sin(t)
y = 2.0 * np.sin(t) * np.cos(t)
path = np.column_stack((x, y))

# Save the path
np.save('figure_eight_path.npy', path)
```

Place your custom paths in the `install/dwa_planner/share/dwa_planner/paths/` directory.

## Topics

### Subscribed Topics
- `/scan` (sensor_msgs/LaserScan): LIDAR scan data
- `/odom` (nav_msgs/Odometry): Odometry data

### Published Topics
- `/cmd_vel` (geometry_msgs/Twist): Velocity commands
- `/global_path` (nav_msgs/Path): Visualization of the global path
- `/dwa_trajectories` (visualization_msgs/MarkerArray): Visualization of evaluated trajectories (red = candidate trajectories, green = best trajectory)
- `/current_goal` (visualization_msgs/Marker): Current goal point

## Visualization in RViz2

To visualize the DWA trajectories and the Stanley controller's performance in RViz2:

1. Launch RViz2:
```bash
ros2 run rviz2 rviz2
```

2. Add the following displays:
   - `Path` display for `/global_path`
   - `MarkerArray` display for `/dwa_trajectories`
   - `Marker` display for `/current_goal`
   - `LaserScan` display for `/scan`
   - `Odometry` display for `/odom`

3. Set the Fixed Frame to `map` in the Global Options.

4. The visualization will show:
   - Multiple red trajectories representing all the candidate trajectories evaluated by DWA
   - One green trajectory representing the best (selected) trajectory
   - The global path as a white line
   - The current goal point as a red sphere
   - The vehicle's position and orientation from odometry
   - The laser scan data

## Algorithm Details

### Dynamic Window Approach (DWA)
DWA is a local path planning algorithm that considers the dynamics of the robot by generating a "dynamic window" of possible velocity commands and selecting the optimal command by evaluating different trajectories.

The implementation uses several cost functions:
- Heading cost: Encourages the robot to face the goal
- Velocity cost: Encourages the robot to maintain higher speeds
- Obstacle cost: Penalizes trajectories that come close to obstacles
- Path cost: Encourages the robot to stay close to the global path

### Stanley Controller
The Stanley controller is a path tracking algorithm originally developed for Stanford's entry in the DARPA Grand Challenge. It calculates the steering angle based on:
- Heading error: Difference between the vehicle's heading and the path's heading
- Cross-track error: Lateral distance between the vehicle and the path

Unlike the DWA algorithm, the Stanley controller is implemented in pure Python to make it easier for students to modify and experiment with. The implementation can be found in the `stanley_controller` method in the `dwa_node.py` file.

## Performance Notes

The core algorithms are implemented in Cython for high performance on embedded platforms like the Jetson Orin Nano. The DWA algorithm is computationally intensive, and the parameters should be tuned based on the available computational resources.

- Decreasing the prediction horizon (`dwa_predict_time`) reduces computation time
- Increasing the time step (`dwa_dt`) reduces computation time but may decrease planning accuracy
- Reducing the velocity and angular velocity resolutions in the DWA algorithm reduces computation time

## License

MIT