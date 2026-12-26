#!/usr/bin/env python3
"""
laser_safety.py - LiDAR-based obstacle detection for UGV02

Subscribes to /scan from RPLidar C1 and publishes safety flags for motion control,
plus distance measurements for all four cardinal directions.

===============================================================================
LESSONS LEARNED - RPLidar C1 + sllidar_ros2 + ROS 2 (January 2026)
===============================================================================

1. HARDWARE vs ROS DRIVER COORDINATE MISMATCH
   -------------------------------------------
   The RPLidar C1 datasheet describes a LEFT-HANDED coordinate system:
     - 0° points OPPOSITE to cable
     - Angles increase CLOCKWISE
   
   But the sllidar_ros2 ROS driver converts to RIGHT-HANDED (ROS convention):
     - 0° points TOWARD the cable (flipped!)
     - Angles increase COUNTER-CLOCKWISE
   
   This conversion is NOT documented well and caused significant debugging time.
   The /scan message outputs: angle_min = -π, angle_max = +π

2. DIRECTION MAPPING (for LiDAR mounted with cable facing REAR of robot)
   ----------------------------------------------------------------------
   
        FRONT (±180°)
            |
    LEFT ---+--- RIGHT
   (-90°)   |   (+90°)
            |
        REAR (0°)
   
   - 0° = REAR (toward cable)
   - +90° = RIGHT (counter-clockwise from rear, looking down at robot)
   - ±180° = FRONT (opposite to cable)
   - -90° = LEFT
   
   IMPORTANT: +90° is RIGHT, not LEFT! This is because ROS uses counter-clockwise
   as positive. Looking down at the robot from above, starting at rear (0°) and
   going counter-clockwise, you reach the RIGHT side first.

3. ANGLE WRAP-AROUND AT ±180°
   ---------------------------
   The front zone spans across the ±180° boundary (e.g., 150° to -150°).
   Simple min/max comparisons fail here. Solution: use angular_distance_deg()
   function that calculates shortest path between two angles.

4. URDF TRANSFORM NOTE
   --------------------
   The URDF laser_joint should have yaw = π (180°) to align the laser frame
   with the robot frame for visualization in RViz and for SLAM/Nav2.
   However, this URDF rotation does NOT affect the raw /scan angles - those
   still need the zone definitions above.

5. EXCLUSION ZONES FOR BODY PROTRUSIONS
   -------------------------------------
   Robot body parts (antennas, masts, etc.) that protrude into the LiDAR's
   field of view will create false obstacle readings. Use the antenna settings in rover_params.yaml
   to mask these out. Each zone is defined by:
     - center_angle: Direction of the protrusion (degrees, same coord system)
     - half_width: Angular width to mask (degrees)
     - max_distance: Ignore readings closer than this in the zone (meters)
   
   To find the angle of a protrusion:
     1. Run with debug=true
     2. Note which direction shows unexpectedly close readings
     3. Use: ros2 topic echo /scan --once | grep -A5 "ranges"
        to find the exact angle (index * 0.5° - 180° approximately)

===============================================================================
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32
import math

# =============================================================================
# SHARED IMPORTS (Phase 1 refactor)
# =============================================================================
# angular_distance_deg was previously a class method (self.angular_distance).
# Now imported from shared math_helpers to eliminate duplication.
# Topic constants prevent typo-induced silent failures.
from ugv_bringup.rover_config import LASER, declare_fixed
from ugv_bringup.stop_distances import MIN_VALID_RANGE, STOPS
from ugv_bringup.utils.math_helpers import angular_distance_deg
from ugv_bringup.utils.constants import (
    TOPIC_SCAN,                     # 'scan'
    TOPIC_SAFETY_LIDAR_FRONT,       # 'safety/min_front_dist'
    TOPIC_SAFETY_LIDAR_REAR,        # 'safety/min_rear_dist'
    TOPIC_SAFETY_LIDAR_LEFT,        # 'safety/min_left_dist'
    TOPIC_SAFETY_LIDAR_RIGHT,       # 'safety/min_right_dist'
)


# =============================================================================
# CONFIGURATION
# =============================================================================

MIN_BLOCKED_POINTS = LASER['min_blocked_points']


def scan_angle(degrees):
    return (degrees + 180.) % 360. - 180.


# =============================================================================
# NODE IMPLEMENTATION
# =============================================================================

class LaserSafety(Node):
    """
    LiDAR obstacle detection node with exclusion zone support.
    
    Publishes:
        /safety/laser/front_clear (Bool)       - False if obstacle in front zone
        /safety/laser/rear_clear (Bool)        - False if obstacle in rear zone
        /safety/min_front_dist (Float32) - Closest obstacle distance, front
        /safety/min_rear_dist (Float32)  - Closest obstacle distance, rear
        /safety/min_left_dist (Float32)  - Closest obstacle distance, left
        /safety/min_right_dist (Float32) - Closest obstacle distance, right
    
    Subscribes:
        /scan (LaserScan) - Raw LiDAR data from sllidar_ros2
    
    Parameters:
        front_stop_distance (float) - Front threshold from scanner (m)
        rear_stop_distance (float)  - Rear threshold from scanner (m)
        zone_half_width (float)     - Half-width of detection zones (degrees)
        debug (bool)                - Print distance diagram to console
        debug_exclusions (bool)     - Print when readings are excluded
    """

    def __init__(self):
        super().__init__('laser_safety')

        # --- Parameters ---
        for name, value in LASER.items():
            if name in ('debug', 'debug_exclusions'):
                self.declare_parameter(name, value)
            else:
                declare_fixed(self, name, value)
        self.zone_half_width = LASER['zone_half_width']
        self.debug = self.get_parameter('debug').value
        self.debug_exclusions = self.get_parameter('debug_exclusions').value

        self.front_center = LASER['front_center_deg']
        self.rear_center = scan_angle(self.front_center + 180.)
        self.left_center = scan_angle(self.front_center + 90.)
        self.right_center = scan_angle(self.front_center - 90.)
        self.exclusion_zones = [('wifi_antenna', LASER['antenna_center_deg'],
                                 LASER['antenna_half_width_deg'], LASER['antenna_mask_range'])]

        # --- Publishers (using topic constants) ---
        self.pub_front_clear = self.create_publisher(Bool, 'safety/laser/front_clear', 1)
        self.pub_rear_clear = self.create_publisher(Bool, 'safety/laser/rear_clear', 1)
        self.pub_min_front = self.create_publisher(Float32, TOPIC_SAFETY_LIDAR_FRONT, 10)
        self.pub_min_rear = self.create_publisher(Float32, TOPIC_SAFETY_LIDAR_REAR, 10)
        self.pub_min_left = self.create_publisher(Float32, TOPIC_SAFETY_LIDAR_LEFT, 10)
        self.pub_min_right = self.create_publisher(Float32, TOPIC_SAFETY_LIDAR_RIGHT, 10)

        # --- Subscriber ---
        self.create_subscription(LaserScan, TOPIC_SCAN, self.scan_callback, 1)

        # Debug throttle counters
        self.debug_counter = 0
        self.exclusion_debug_counter = 0

        # Log startup info
        self.get_logger().info(
            f'Laser Safety started | '
            f'front={STOPS.lidar_front}m, rear={STOPS.lidar_rear}m, zone_width=±{self.zone_half_width}°, '
            f'debug={self.debug}'
        )
        
        if self.exclusion_zones:
            self.get_logger().info(f'Exclusion zones configured:')
            for zone in self.exclusion_zones:
                name, center, half_width, max_dist = zone
                self.get_logger().info(
                    f'  - {name}: {center}° ±{half_width}°, ignore if < {max_dist}m'
                )
        else:
            self.get_logger().info('No exclusion zones configured')

    # -------------------------------------------------------------------------
    # Angle Utilities
    # -------------------------------------------------------------------------

    def in_zone(self, angle_deg: float, zone_center: float) -> bool:
        """Check if angle is within zone_half_width of zone_center."""
        # angular_distance_deg imported from ugv_bringup.utils.math_helpers
        return angular_distance_deg(angle_deg, zone_center) <= self.zone_half_width

    # -------------------------------------------------------------------------
    # Exclusion Zone Check
    # -------------------------------------------------------------------------

    def is_excluded(self, angle_deg: float, distance: float) -> bool:
        """
        Check if a reading should be excluded (body protrusion).
        
        Returns True if the reading falls within an exclusion zone AND
        is closer than that zone's max_distance threshold.
        
        Readings beyond max_distance are kept - they're real obstacles.
        """
        for zone in self.exclusion_zones:
            name, center, half_width, max_dist = zone
            
            # Check if angle is within this exclusion zone
            # angular_distance_deg imported from ugv_bringup.utils.math_helpers
            if angular_distance_deg(angle_deg, center) <= half_width:
                # Within angular range - check distance
                if distance < max_dist:
                    # This is a body protrusion, exclude it
                    if self.debug_exclusions:
                        self.exclusion_debug_counter += 1
                        if self.exclusion_debug_counter >= 50:  # Throttle output
                            self.exclusion_debug_counter = 0
                            self.get_logger().info(
                                f'Excluded: {name} @ {angle_deg:.1f}°, {distance:.2f}m'
                            )
                    return True
        
        return False

    # -------------------------------------------------------------------------
    # Scan Processing
    # -------------------------------------------------------------------------

    def scan_callback(self, msg: LaserScan):
        """Process LiDAR scan and publish safety flags + distances."""
        
        # Do not convert a missing scan into four fresh clear distances.
        if not msg.ranges or not any(math.isfinite(r) and r >= MIN_VALID_RANGE
                                     for r in msg.ranges):
            self.pub_min_front.publish(Float32(data=0.0))
            self.pub_min_rear.publish(Float32(data=0.0))
            return

        # Track minimum distance in each zone
        min_dist = {
            'front': float('inf'),
            'rear': float('inf'),
            'left': float('inf'),
            'right': float('inf')
        }
        
        # Count blocked points for front/rear (for noise filtering)
        blocked = {'front': 0, 'rear': 0}

        # Process each range reading
        angle_rad = msg.angle_min
        for distance in msg.ranges:
            angle_deg = math.degrees(angle_rad)
            angle_rad += msg.angle_increment

            # Skip invalid readings
            if not math.isfinite(distance) or distance < MIN_VALID_RANGE:
                continue

            # Skip excluded readings (body protrusions)
            if self.is_excluded(angle_deg, distance):
                continue

            # Classify into zones
            if self.in_zone(angle_deg, self.front_center):
                min_dist['front'] = min(min_dist['front'], distance)
                if STOPS.front_blocked(distance):
                    blocked['front'] += 1

            elif self.in_zone(angle_deg, self.rear_center):
                min_dist['rear'] = min(min_dist['rear'], distance)
                if STOPS.rear_blocked(distance):
                    blocked['rear'] += 1

            elif self.in_zone(angle_deg, self.left_center):
                min_dist['left'] = min(min_dist['left'], distance)

            elif self.in_zone(angle_deg, self.right_center):
                min_dist['right'] = min(min_dist['right'], distance)

        # --- Safety decision ---
        front_clear = blocked['front'] < MIN_BLOCKED_POINTS
        rear_clear = blocked['rear'] < MIN_BLOCKED_POINTS

        # --- Publish safety flags ---
        self.pub_front_clear.publish(Bool(data=front_clear))
        self.pub_rear_clear.publish(Bool(data=rear_clear))

        # --- Publish distances (cap inf to max_range) ---
        for zone in min_dist:
            if math.isinf(min_dist[zone]):
                min_dist[zone] = msg.range_max

        self.pub_min_front.publish(Float32(data=min_dist['front']))
        self.pub_min_rear.publish(Float32(data=min_dist['rear']))
        self.pub_min_left.publish(Float32(data=min_dist['left']))
        self.pub_min_right.publish(Float32(data=min_dist['right']))

        # --- Debug output (~1 Hz) ---
        if self.debug:
            self.debug_counter += 1
            if self.debug_counter >= 10:
                self.debug_counter = 0
                fb = "[BLOCK]" if not front_clear else ""
                rb = "[BLOCK]" if not rear_clear else ""
                self.get_logger().info(
                    f"\n       FRONT: {min_dist['front']:.2f}m {fb}\n"
                    f"         |\n"
                    f"  L -----+------ R\n"
                    f"  {min_dist['left']:.2f}m   |   {min_dist['right']:.2f}m\n"
                    f"         |\n"
                    f"       REAR: {min_dist['rear']:.2f}m {rb}"
                )


# =============================================================================
# ENTRY POINT
# =============================================================================

def main(args=None):
    rclpy.init(args=args)
    node = LaserSafety()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
