#!/usr/bin/env python3
"""Publish the verified offline occupancy grid for Stage B playback visualization."""

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from go2_navigation.map_io import read_aligned_grid


class NavMapPreview(Node):
    def __init__(self):
        super().__init__('nav_map_preview')
        path = self.declare_parameter('alignment_file', '').value
        grid, config, _ = read_aligned_grid(path)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(OccupancyGrid, '/map', qos)
        message = OccupancyGrid()
        message.header.frame_id = 'map_nav'
        message.header.stamp = self.get_clock().now().to_msg()
        message.info.map_load_time = message.header.stamp
        message.info.resolution = config['resolution']
        message.info.height, message.info.width = grid.shape
        message.info.origin.position.x, message.info.origin.position.y = config['origin'][:2]
        message.info.origin.orientation.w = 1.0
        message.data = grid.ravel().tolist()
        self.publisher.publish(message)
        self.get_logger().info(f'Published Stage B map preview {message.info.width}x{message.info.height}')


def main():
    rclpy.init()
    node = None
    try:
        node = NavMapPreview()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
