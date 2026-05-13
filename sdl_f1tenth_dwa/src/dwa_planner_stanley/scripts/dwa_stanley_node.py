#!/usr/bin/env python3

import rclpy
from dwa_planner_stanley.dwa_stanley_node import DWAStanleyNode

def main():
    rclpy.init()
    node = DWAStanleyNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main() 