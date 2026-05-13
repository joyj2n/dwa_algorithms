#!/usr/bin/env python3

import rclpy
from dwa_planner_stanley.test_publisher import TestPublisher

def main():
    rclpy.init()
    node = TestPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main() 