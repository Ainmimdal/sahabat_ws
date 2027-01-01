"""Masked beams must not look like free space."""

import math

import rclpy
from sensor_msgs.msg import LaserScan
from shbat_pkg.scan_filter import ScanFilter


def test_masked_and_near_beams_are_invalid_and_far_beams_are_clear():
    rclpy.init()
    node = ScanFilter()
    try:
        node.filter_zones_rad, node.max_range = [(-0.1, 0.1)], 8.0
        sent = []
        node.pub.publish = sent.append
        scan = LaserScan(
            angle_min=-1.0, angle_increment=0.5, range_min=0.05,
            range_max=30.0,
            ranges=[2.0, 20.0, 3.0, 0.02, math.inf])
        node.scan_callback(scan)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    assert list(sent[0].ranges) == [2.0, math.inf, 0.0, 0.0, math.inf]
    assert sent[0].range_min > 0.0
