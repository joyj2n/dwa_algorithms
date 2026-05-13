#!/usr/bin/env python3

import os
import math
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.parameter import Parameter

from std_msgs.msg import Header, ColorRGBA
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Vector3
from visualization_msgs.msg import Marker, MarkerArray

class VisualizationNode(Node):
    """
    ROS2 Node for visualizing DWA and Stanley control in RViz2
    """
    def __init__(self):
        super().__init__('visualization_node')
        
        # Declare parameters
        self.declare_parameter('use_sim_time', True)
        self.declare_parameter('update_rate', 10.0)  # Hz
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('vehicle_frame', 'base_link')
        
        # Topic parameters
        self.declare_parameter('topics.global_path', '/global_path')
        self.declare_parameter('topics.trajectory', '/trajectory')
        self.declare_parameter('topics.candidate_trajectories', '/candidate_trajectories')
        self.declare_parameter('topics.odom', '/odom')
        
        # Visualization parameters
        self.declare_parameter('viz.vehicle_length', 0.4)
        self.declare_parameter('viz.vehicle_width', 0.2)
        self.declare_parameter('viz.vehicle_height', 0.1)
        self.declare_parameter('viz.trajectory_width', 0.05)
        self.declare_parameter('viz.path_width', 0.03)
        self.declare_parameter('viz.candidate_width', 0.02)
        
        # Get parameters
        self.use_sim_time = self.get_parameter('use_sim_time').value
        self.update_rate = self.get_parameter('update_rate').value
        self.global_frame = self.get_parameter('global_frame').value
        self.vehicle_frame = self.get_parameter('vehicle_frame').value
        
        # Topic names
        self.global_path_topic = self.get_parameter('topics.global_path').value
        self.trajectory_topic = self.get_parameter('topics.trajectory').value
        self.candidate_trajectories_topic = self.get_parameter('topics.candidate_trajectories').value
        self.odom_topic = self.get_parameter('topics.odom').value
        
        # Visualization parameters
        self.vehicle_length = self.get_parameter('viz.vehicle_length').value
        self.vehicle_width = self.get_parameter('viz.vehicle_width').value
        self.vehicle_height = self.get_parameter('viz.vehicle_height').value
        self.trajectory_width = self.get_parameter('viz.trajectory_width').value
        self.path_width = self.get_parameter('viz.path_width').value
        self.candidate_width = self.get_parameter('viz.candidate_width').value
        
        # Initialize data
        self.global_path = None
        self.trajectory = None
        self.candidate_trajectories = None
        self.vehicle_pose = None
        
        # Publishers
        self.vehicle_marker_pub = self.create_publisher(
            Marker,
            '/visualization/vehicle',
            1
        )
        
        self.goal_marker_pub = self.create_publisher(
            Marker,
            '/visualization/goal',
            1
        )
        
        self.path_marker_pub = self.create_publisher(
            Marker,
            '/visualization/path',
            1
        )
        
        self.trajectory_marker_pub = self.create_publisher(
            Marker,
            '/visualization/trajectory',
            1
        )
        
        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            10
        )
        
        self.global_path_sub = self.create_subscription(
            Path,
            self.global_path_topic,
            self.global_path_callback,
            1
        )
        
        self.trajectory_sub = self.create_subscription(
            Path,
            self.trajectory_topic,
            self.trajectory_callback,
            1
        )
        
        self.candidate_trajectories_sub = self.create_subscription(
            MarkerArray,
            self.candidate_trajectories_topic,
            self.candidate_trajectories_callback,
            1
        )
        
        # Timer for visualization updates
        self.viz_timer = self.create_timer(1.0 / self.update_rate, self.visualization_callback)
        
        self.get_logger().info("Visualization Node initialized")
    
    def odom_callback(self, msg):
        """
        Callback for odometry message
        
        Args:
            msg (Odometry): Odometry message
        """
        self.vehicle_pose = msg.pose.pose
    
    def global_path_callback(self, msg):
        """
        Callback for global path message
        
        Args:
            msg (Path): Path message
        """
        self.global_path = msg
    
    def trajectory_callback(self, msg):
        """
        Callback for trajectory message
        
        Args:
            msg (Path): Path message
        """
        self.trajectory = msg
    
    def candidate_trajectories_callback(self, msg):
        """
        Callback for candidate trajectories message
        
        Args:
            msg (MarkerArray): MarkerArray message
        """
        self.candidate_trajectories = msg
    
    def visualization_callback(self):
        """
        Timer callback for visualization updates
        """
        # Publish vehicle marker
        if self.vehicle_pose is not None:
            self.publish_vehicle_marker()
        
        # Publish path marker
        if self.global_path is not None:
            self.publish_path_marker()
        
        # Publish trajectory marker
        if self.trajectory is not None:
            self.publish_trajectory_marker()
    
    def publish_vehicle_marker(self):
        """
        Publish vehicle marker for visualization
        """
        marker = Marker()
        marker.header.frame_id = self.global_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "vehicle"
        marker.id = 0
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        
        # Set pose
        marker.pose = self.vehicle_pose
        
        # Set size
        marker.scale.x = self.vehicle_length
        marker.scale.y = self.vehicle_width
        marker.scale.z = self.vehicle_height
        
        # Set color
        marker.color.r = 0.0
        marker.color.g = 0.7
        marker.color.b = 0.0
        marker.color.a = 0.7
        
        self.vehicle_marker_pub.publish(marker)
    
    def publish_path_marker(self):
        """
        Publish global path marker for visualization
        """
        marker = Marker()
        marker.header.frame_id = self.global_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "global_path"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        
        # Set line properties
        marker.scale.x = self.path_width  # line width
        marker.color.r = 0.0
        marker.color.g = 0.0
        marker.color.b = 0.9
        marker.color.a = 0.8
        
        # Add path points
        for pose in self.global_path.poses:
            p = Point()
            p.x = pose.pose.position.x
            p.y = pose.pose.position.y
            p.z = 0.05  # small z-offset for visualization
            marker.points.append(p)
        
        self.path_marker_pub.publish(marker)
    
    def publish_trajectory_marker(self):
        """
        Publish trajectory marker for visualization
        """
        if len(self.trajectory.poses) == 0:
            return
            
        marker = Marker()
        marker.header.frame_id = self.global_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "trajectory"
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        
        # Set line properties
        marker.scale.x = self.trajectory_width  # line width
        marker.color.r = 0.0
        marker.color.g = 0.9
        marker.color.b = 0.0
        marker.color.a = 0.8
        
        # Add trajectory points
        for pose in self.trajectory.poses:
            p = Point()
            p.x = pose.pose.position.x
            p.y = pose.pose.position.y
            p.z = 0.07  # slightly above path for visibility
            marker.points.append(p)
        
        self.trajectory_marker_pub.publish(marker)
        
        # Also publish goal marker at the last trajectory point
        self.publish_goal_marker(self.trajectory.poses[-1].pose.position)
    
    def publish_goal_marker(self, position):
        """
        Publish goal marker at the target point
        
        Args:
            position: Position of the goal point
        """
        marker = Marker()
        marker.header.frame_id = self.global_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "goal"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        
        # Set position
        marker.pose.position.x = position.x
        marker.pose.position.y = position.y
        marker.pose.position.z = 0.1
        marker.pose.orientation.w = 1.0
        
        # Set size
        marker.scale.x = 0.2
        marker.scale.y = 0.2
        marker.scale.z = 0.2
        
        # Set color
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 0.7
        
        self.goal_marker_pub.publish(marker)

def main(args=None):
    rclpy.init(args=args)
    try:
        node = VisualizationNode()
        rclpy.spin(node)
    except Exception as e:
        print(f"Error in Visualization Node: {e}")
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main() 