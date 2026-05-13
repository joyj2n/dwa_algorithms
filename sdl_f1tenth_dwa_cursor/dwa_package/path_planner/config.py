#!/usr/bin python3

# 2024 System Dynamics Lab (SDL) at Pusan National University
#
# Professor : Seunghun Baek
# Authors   : Jaewoon Lee (M.S student at SDL), email: jaewoon99@pusan.ac.kr
#             Jaewon Lee  (M.S student at SDL), email: risiowon@pusan.ac.kr

"""Configuration parameters for path planning"""

# Map parameters
MAP_RESOLUTION = 0.05  # meters per pixel
OBSTACLE_THRESHOLD = 250  # Values less than 250 (free space) are treated as obstacles
GOAL = (140, 110)

# Visualization parameters
PLOT_FIGURE_SIZE = (10, 10)
PATH_COLOR = 'red'
START_COLOR = 'green'
GOAL_COLOR = 'red'

# A* parameters
ASTAR_WEIGHT = 1.0
ASTAR_MOVEMENT_DIRECTIONS = [
    (0, 1), (1, 0), (0, -1), (-1, 0),  # 4-connectivity
    (1, 1), (-1, 1), (1, -1), (-1, -1)  # 8-connectivity
]

# RRT parameters
RRT_MAX_ITERATIONS = 1000
RRT_STEP_SIZE = 5.0
RRT_GOAL_SAMPLE_RATE = 0.1

# RRT* parameters
RRTSTAR_MAX_ITERATIONS = 1000
RRTSTAR_STEP_SIZE = 5.0
RRTSTAR_NEIGHBOR_RADIUS = 10.0
