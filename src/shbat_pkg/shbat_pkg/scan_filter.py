#!/usr/bin/env python3
"""
Laser Scan Filter Node

Filters out specific angle ranges from LIDAR scan to remove
static obstacles like robot frame beams.

Subscribes: /scan_raw (original LIDAR data)
Publishes:  /scan (filtered LIDAR data)

Configure the filter zones in the parameters below.
"""

from array import array
import math

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_filter')

        self.declare_parameter('filter_zones', [85.0, 95.0, -95.0, -85.0])
        self.declare_parameter('min_range', 0.10)
        self.declare_parameter('max_range', 12.0)
        self.declare_parameter('input_topic', '/scan_raw')
        self.declare_parameter('output_topic', '/scan')

        filter_zones_flat = self.get_parameter('filter_zones').value
        self.min_range = self.get_parameter('min_range').value
        self.max_range = self.get_parameter('max_range').value
        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value

        self.filter_zones_rad = []
        self.mask = None
        for i in range(0, len(filter_zones_flat), 2):
            if i + 1 < len(filter_zones_flat):
                start_deg = filter_zones_flat[i]
                end_deg = filter_zones_flat[i + 1]
                start_rad = math.radians(start_deg)
                end_rad = math.radians(end_deg)
                self.filter_zones_rad.append((min(start_rad, end_rad), max(start_rad, end_rad)))

        self.get_logger().info('Scan filter initialized:')
        self.get_logger().info(f'  Input: {input_topic}')
        self.get_logger().info(f'  Output: {output_topic}')
        self.get_logger().info(f'  Min range: {self.min_range}m')
        self.get_logger().info(f'  Max range: {self.max_range}m')
        self.get_logger().info(f'  Filter zones (deg): {filter_zones_flat}')

        self.pub = self.create_publisher(LaserScan, output_topic, 10)
        self.sub = self.create_subscription(LaserScan, input_topic, self.scan_callback, 10)

    def scan_callback(self, msg: LaserScan):

        filtered_msg = LaserScan()
        filtered_msg.header = msg.header
        filtered_msg.angle_min = msg.angle_min
        filtered_msg.angle_max = msg.angle_max
        filtered_msg.angle_increment = msg.angle_increment
        filtered_msg.time_increment = msg.time_increment
        filtered_msg.scan_time = msg.scan_time
        filtered_msg.range_min = max(msg.range_min, self.min_range)
        filtered_msg.range_max = min(msg.range_max, self.max_range)

        # inf means "looked, nothing within range" and lets the costmaps clear
        # people who have left. Masked beams did not look: 0.0 is below
        # range_min, so every reader skips them.
        ranges = np.asarray(msg.ranges, dtype=np.float32).copy()
        if self.mask is None or len(self.mask) != len(ranges):
            angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
            self.mask = np.zeros(len(ranges), dtype=bool)
            for zone_min, zone_max in self.filter_zones_rad:
                self.mask |= (angles >= zone_min) & (angles <= zone_max)
        too_near = ranges < self.min_range
        ranges[ranges > self.max_range] = math.inf
        ranges[self.mask | too_near | np.isnan(ranges)] = 0.0

        filtered_msg.ranges = array('f', ranges.tobytes())
        filtered_msg.intensities = msg.intensities

        self.pub.publish(filtered_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
