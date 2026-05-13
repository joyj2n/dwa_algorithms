#!/usr/bin/env python3

import rclpy
from dwa_planner_stanley.visualization import VisualizationNode

def main():
    rclpy.init()
    node = VisualizationNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main() 