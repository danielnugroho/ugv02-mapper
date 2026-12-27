"""Remove near-field reflections from SLAM's copy of the scanner data."""
from copy import copy
from ctypes import c_float
import math

from .rover_config import SLAM_SCAN, declare_fixed


def filtered_scan(scan, minimum=SLAM_SCAN['min_range']):
    """Keep the original frame, timestamp and beam indices. A masked ray is unknown."""
    # LaserScan stores exactly 12 cm as 0.119999997... in float32.
    minimum = c_float(minimum).value
    out = copy(scan)
    out.ranges = scan.ranges[:]
    usable = False
    for i, distance in enumerate(scan.ranges):
        if not math.isfinite(distance):
            continue
        if distance < minimum:
            out.ranges[i] = math.nan
        elif scan.range_min <= distance <= scan.range_max:
            usable = True
    return out if usable else None


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from .utils.constants import TOPIC_SCAN, TOPIC_SLAM_SCAN

    rclpy.init(args=args)
    node = rclpy.create_node('slam_scan_filter')
    try:
        for name, value in SLAM_SCAN.items():
            declare_fixed(node, name, value)
        publisher = node.create_publisher(LaserScan, TOPIC_SLAM_SCAN, 1)

        def receive(scan):
            filtered = filtered_scan(scan)
            if filtered is not None:
                publisher.publish(filtered)

        node.create_subscription(LaserScan, TOPIC_SCAN, receive, qos_profile_sensor_data)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
