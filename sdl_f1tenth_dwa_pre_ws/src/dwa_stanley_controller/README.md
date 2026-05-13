# DWA Planner and Stanley Controller for F1TENTH

This package contains a ROS2 Foxy implementation of the Dynamic Window Approach (DWA) for local planning and the Stanley Controller for path tracking, designed for F1TENTH vehicles.

## Overview

The package consists of two main components:

1. **DWA Planner** (`dwa_planner.py`)
   - Implements the Dynamic Window Approach for local planning and obstacle avoidance
   - Generates and evaluates multiple trajectories
   - Selects optimal trajectory based on goal-directedness, speed, and obstacle avoidance
   - Visualizes trajectories in RVIZ2

2. **Stanley Controller** (`stanley_controller.py`)
   - Implements the Stanley algorithm for path tracking
   - Controls steering to follow reference paths
   - Computes cross-track error and heading error for control
   - Visualizes target points in RVIZ2

## Educational Purpose

This package is designed for educational purposes, with clearly marked sections for students to implement their own DWA and Stanley algorithms. The key areas for student modifications are:

- `plan()` method in `dwa_planner.py` - Main DWA algorithm implementation
- `stanley_control()` method in `stanley_controller.py` - Main Stanley algorithm implementation

## Dependencies

- ROS2 Foxy
- Particle Filter for odometry
- F1TENTH vehicle platform
- Python packages: numpy, math

## Usage

### Building

```bash
cd ~/sdl_f1tenth_dwa_pre_ws
colcon build --packages-select dwa_stanley_controller
source install/setup.bash
```

### Running

To run the DWA planner:
```bash
ros2 launch dwa_stanley_controller dwa.launch.py
```

To run the Stanley controller:
```bash
ros2 launch dwa_stanley_controller stanley.launch.py
```

To run both:
```bash
ros2 launch dwa_stanley_controller both.launch.py
```

## Configuration

Parameters can be modified in the configuration files:
- `config/dwa_params.yaml` - Parameters for DWA planner
- `config/stanley_params.yaml` - Parameters for Stanley controller

## ROS2 Interfaces

### Subscriptions
- `/pf/pose/odom` (nav_msgs/Odometry) - Vehicle odometry from particle filter
- `/scan` (sensor_msgs/LaserScan) - Laser scan data for obstacle detection
- `/waypoint` (geometry_msgs/Point) - Goal point for DWA
- `/reference_path` (nav_msgs/Path) - Reference path for Stanley controller

### Publications
- `/drive` (ackermann_msgs/AckermannDriveStamped) - Drive commands for the vehicle
- `/dwa_trajectories` (visualization_msgs/MarkerArray) - Visualization of DWA trajectories
- `/selected_trajectory` (visualization_msgs/Marker) - Visualization of the selected trajectory
- `/stanley_target` (visualization_msgs/Marker) - Visualization of Stanley target point

## Visualization

All visualizations can be viewed in RVIZ2 using the appropriate topics.