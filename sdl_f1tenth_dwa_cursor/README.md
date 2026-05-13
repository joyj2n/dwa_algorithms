# F1TENTH DWA Controller

This package provides a Dynamic Window Approach (DWA) controller for F1TENTH vehicles, integrated with a Stanley controller for path tracking. The implementation focuses on high performance for real-time operation on F1TENTH platforms.

## Features

- Dynamic Window Approach (DWA) for local obstacle avoidance
- Stanley controller for path tracking
- RViz2 visualization for candidate and best trajectories
- Configurable parameters through YAML files
- Performance-critical components implemented in Cython
- Suitable for educational purposes with clear visualization

## Usage

The package provides two main executables:
- `dwa_stanley_controller`: Runs the DWA and Stanley controller nodes
- `rviz2_visualization`: Launches RViz2 with a configuration for visualizing trajectories

### Launch Files

- `launch_dwa_stanley.py`: Launches both the controller and visualization nodes

### Configuration

All parameters for DWA and Stanley controllers can be configured in:
- `config/dwa_params.yaml`
- `config/stanley_params.yaml`

## Requirements

- ROS 2 (Humble or newer)
- F1TENTH vehicle setup
- Cython (for optimized components)

## License

MIT License 