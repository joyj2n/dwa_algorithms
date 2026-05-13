#!/usr/bin/env python3

"""
Visualization node for DWA and Stanley controller
This node provides visualization for the DWA and Stanley controller.
"""

import rclpy
from rclpy.node import Node
import tf2_ros
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA


class VisualizationNode(Node):
    """
    Visualization node for DWA and Stanley controller
    """
    
    def __init__(self):
        """Initialize the visualization node"""
        super().__init__('dwa_visualization')
        
        # Declare parameters
        self.declare_parameter('global_path_topic', '/global_path')
        self.declare_parameter('candidates_topic', '/dwa/candidates')
        self.declare_parameter('best_trajectory_topic', '/dwa/best_trajectory')
        
        # Get parameters
        self.global_path_topic = self.get_parameter('global_path_topic').value
        self.candidates_topic = self.get_parameter('candidates_topic').value
        self.best_trajectory_topic = self.get_parameter('best_trajectory_topic').value
        
        # Initialize TF listener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Initialize publishers and subscribers
        self.init_subscribers()
        
        # Initialize state variables
        self.global_path = None
        self.candidates = None
        self.best_trajectory = None
        
        # Timer for publishing TF frames
        self.create_timer(0.1, self.publish_tf_frames)
        
        self.get_logger().info('Visualization node initialized')
    
    def init_subscribers(self):
        """Initialize subscribers"""
        # Subscribe to global path
        self.global_path_sub = self.create_subscription(
            Path,
            self.global_path_topic,
            self.global_path_callback,
            10
        )
        
        # Subscribe to candidate trajectories
        self.candidates_sub = self.create_subscription(
            MarkerArray,
            self.candidates_topic,
            self.candidates_callback,
            10
        )
        
        # Subscribe to best trajectory
        self.best_trajectory_sub = self.create_subscription(
            Marker,
            self.best_trajectory_topic,
            self.best_trajectory_callback,
            10
        )
    
    def global_path_callback(self, msg):
        """Process global path messages"""
        self.global_path = msg
        self.get_logger().debug('Received global path')
    
    def candidates_callback(self, msg):
        """Process candidate trajectories messages"""
        self.candidates = msg
        self.get_logger().debug('Received candidate trajectories')
    
    def best_trajectory_callback(self, msg):
        """Process best trajectory messages"""
        self.best_trajectory = msg
        self.get_logger().debug('Received best trajectory')
    
    def publish_tf_frames(self):
        """Publish necessary TF frames for visualization"""
        # If we don't have any data, return
        if self.global_path is None:
            return
        
        # Publish map to odom transform if needed
        try:
            # Check if we can get the transform from base_link to map
            _ = self.tf_buffer.lookup_transform(
                'map',
                'base_link',
                rclpy.time.Time(),
                rclpy.duration.Duration(seconds=0.1)
            )
        except TransformException:
            # If we can't get the transform, publish a static one
            static_transform = TransformStamped()
            static_transform.header.stamp = self.get_clock().now().to_msg()
            static_transform.header.frame_id = 'map'
            static_transform.child_frame_id = 'odom'
            
            # Identity transform
            static_transform.transform.translation.x = 0.0
            static_transform.transform.translation.y = 0.0
            static_transform.transform.translation.z = 0.0
            static_transform.transform.rotation.x = 0.0
            static_transform.transform.rotation.y = 0.0
            static_transform.transform.rotation.z = 0.0
            static_transform.transform.rotation.w = 1.0


def main(args=None):
    rclpy.init(args=args)
    node = VisualizationNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main() 