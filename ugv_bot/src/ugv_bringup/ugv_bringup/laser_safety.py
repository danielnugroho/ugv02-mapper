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
   field of view will create false obstacle readings. Use EXCLUSION_ZONES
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

STOP_DISTANCE = 0.35      # Stop if obstacle closer than this (meters)
MIN_VALID_RANGE = 0.05    # LiDAR minimum range - ignore readings below this
MIN_BLOCKED_POINTS = 3    # Require multiple points to trigger stop (noise filter)

# Zone centers (degrees) - for cable facing REAR
# See diagram in docstring above
FRONT_CENTER = 180.0
REAR_CENTER = 0.0
LEFT_CENTER = -90.0
RIGHT_CENTER = 90.0
ZONE_HALF_WIDTH = 30.0    # Each zone is ±30° from center (60° arc)


# =============================================================================
# EXCLUSION ZONES - Mask out robot body protrusions
# =============================================================================
# Each exclusion zone is a tuple: (name, center_angle, half_width, max_distance)
#   - name: Human-readable label for logging
#   - center_angle: Direction of protrusion in scan coordinates (degrees)
#   - half_width: How wide to mask (degrees) - use ±2-5° for thin antennas
#   - max_distance: Ignore readings CLOSER than this distance (meters)
#                   Readings beyond this are real obstacles and kept.
#
# FINDING THE ANGLE OF YOUR PROTRUSION:
# -------------------------------------
# Method 1: Visual estimation based on physical position
#   Looking down at robot with REAR at bottom (0°):
#     - Front-right corner: ~+135°
#     - Front-left corner: ~-135°
#     - Right side: +90°
#     - Left side: -90°
#
# Method 2: Use debug mode
#   ros2 run ugv_bringup laser_safety --ros-args -p debug:=true
#   Note which zone shows unexpectedly close readings.
#
# Method 3: Analyze raw scan data
#   ros2 topic echo /scan --once
#   Find suspiciously close readings, note the array index.
#   Angle (deg) = -180 + (index * 0.5)  [approximately, at 0.5° resolution]
#
# EXAMPLE CONFIGURATIONS:
# -----------------------
# WiFi antenna sticking up at front-right (~+135°), about 15cm from LiDAR:
#   ('wifi_antenna', 135.0, 5.0, 0.20)
#
# GNSS antenna at front-left (~-135°), about 20cm away:
#   ('gnss_antenna', -135.0, 5.0, 0.25)
#
# FORMAT: (name, center_angle_deg, half_width_deg, max_distance_m)

EXCLUSION_ZONES = [
    # Uncomment and adjust these based on your robot's configuration:
    ('wifi_antenna', 70.0, 5.0, 0.20),
    # ('gnss_antenna', -135.0, 5.0, 0.25),
]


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
        stop_distance (float)       - Obstacle detection threshold (m)
        zone_half_width (float)     - Half-width of detection zones (degrees)
        debug (bool)                - Print distance diagram to console
        debug_exclusions (bool)     - Print when readings are excluded
    """

    def __init__(self):
        super().__init__('laser_safety')

        # --- Parameters ---
        self.declare_parameter('stop_distance', STOP_DISTANCE)
        self.declare_parameter('zone_half_width', ZONE_HALF_WIDTH)
        self.declare_parameter('debug', False)
        self.declare_parameter('debug_exclusions', False)

        self.stop_dist = self.get_parameter('stop_distance').value
        self.zone_half_width = self.get_parameter('zone_half_width').value
        self.debug = self.get_parameter('debug').value
        self.debug_exclusions = self.get_parameter('debug_exclusions').value

        # Zone centers (fixed for cable-facing-rear mount)
        self.front_center = FRONT_CENTER
        self.rear_center = REAR_CENTER
        self.left_center = LEFT_CENTER
        self.right_center = RIGHT_CENTER

        # Load exclusion zones
        self.exclusion_zones = EXCLUSION_ZONES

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
            f'stop={self.stop_dist}m, zone_width=±{self.zone_half_width}°, '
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
                if distance < self.stop_dist:
                    blocked['front'] += 1

            elif self.in_zone(angle_deg, self.rear_center):
                min_dist['rear'] = min(min_dist['rear'], distance)
                if distance < self.stop_dist:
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
