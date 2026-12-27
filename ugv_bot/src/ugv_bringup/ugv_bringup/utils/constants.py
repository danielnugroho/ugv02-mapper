"""Shared constants. Motion values are frozen when this process starts.

The SLAM launch pins the same validated hardware profile for the bridge,
mission executor and Nav2. Explicit mission speed commands remain supported.
"""
from ugv_bringup.profile_store import process_profile
from ugv_bringup.rover_config import BRIDGE, PROTECTION

HARDWARE = process_profile()

SPEED_FORWARD = HARDWARE.speed_forward
SPEED_REVERSE = HARDWARE.speed_reverse
# With no S step, either direction can use its own full profile speed.
MISSION_SPEED_LIMIT = max(SPEED_FORWARD, SPEED_REVERSE)
ARC_LINEAR = HARDWARE.arc_linear
ARC_ANGULAR = HARDWARE.arc_angular
SPEED_PIVOT = HARDWARE.speed_pivot
ACCEL_LIMIT_LINEAR = HARDWARE.accel_limit_linear
ACCEL_LIMIT_ANGULAR = HARDWARE.accel_limit_angular
DRIVE_TOLERANCE = HARDWARE.drive_tolerance
DRIVE_SLOW_ZONE = HARDWARE.drive_slow_zone
DRIVE_SLOW_SPEED = HARDWARE.drive_slow_speed
TURN_TOLERANCE_DEG = HARDWARE.turn_tolerance_deg
TURN_SLOW_ZONE_DEG = HARDWARE.turn_slow_zone_deg
TURN_SLOW_LINEAR = HARDWARE.turn_slow_linear
TURN_SLOW_ANGULAR = HARDWARE.turn_slow_angular
SETTLE_TIME = HARDWARE.settle_time
COMMAND_TIMEOUT = HARDWARE.command_timeout

# =============================================================================
# 3. TIMING
# =============================================================================
CONTROL_RATE_HZ = PROTECTION.control_rate_hz
CONTROL_PERIOD = 1.0 / CONTROL_RATE_HZ
CMD_PUBLISH_RATE_HZ = CONTROL_RATE_HZ


# =============================================================================
# 4. FRAME NAMES
# =============================================================================
# These MUST match:
#   - ugv02.urdf              (robot model)
#   - ekf.yaml                (sensor fusion config)
#   - slam_toolbox_*.yaml     (SLAM config)
#   - ugv_slam_launch.py      (launch file)
#
# If ANY of these disagree, you get silent failures where TF lookups
# return nothing and nodes quietly produce garbage output.
#
# REP-105 TF chain:
#   map â†’ odom â†’ base_link â†’ laser
#    â†‘      â†‘        â†‘          â†‘
#   SLAM   EKF    URDF/RSP    URDF/RSP
# =============================================================================

FRAME_BASE_LINK = 'base_link'   # Root frame of the robot body
FRAME_ODOM = 'odom'             # Odometry origin (published by EKF)
FRAME_MAP = 'map'               # Map origin (published by SLAM)
FRAME_LASER = 'laser'           # LiDAR sensor frame
FRAME_IMU = 'imu_link'          # IMU sensor frame


# =============================================================================
# 5. TOPIC NAMES
# =============================================================================
# Centralized topic names prevent typo-induced silent failures.
# A misspelled topic name in ROS 2 doesn't error â€” it just creates
# a new topic that nothing subscribes to, and you waste hours debugging.
# =============================================================================

TOPIC_CMD_VEL = 'cmd_vel'                       # Twist commands to motors
TOPIC_ODOM_RAW = 'odom'                         # Raw wheel odometry
TOPIC_ODOM_FILTERED = '/odometry/filtered'      # EKF-fused odometry
TOPIC_IMU = '/imu/data'                         # BNO085 IMU data
TOPIC_IMU_RAW = 'imu/data_raw'                  # ESP32 chassis IMU (noisy)
TOPIC_SCAN = 'scan'                             # LiDAR scan data
TOPIC_SLAM_SCAN = 'scan_slam'                   # SLAM-only copy with near hits removed
TOPIC_TELEMETRY = 'ugv/telemetry'               # Raw ESP32 JSON telemetry

# Safety topics (published by laser_safety and virtual_bumper)
TOPIC_SAFETY_FRONT = 'safety/front_clear'       # Bool â€” safe to move forward
TOPIC_SAFETY_REAR = 'safety/rear_clear'         # Bool â€” safe to move backward
TOPIC_SAFETY_DIST_LEFT = 'safety/dist_left'     # Float32 â€” ultrasonic left
TOPIC_SAFETY_DIST_RIGHT = 'safety/dist_right'   # Float32 â€” ultrasonic right
TOPIC_SAFETY_LIDAR_FRONT = 'safety/min_front_dist'   # Float32 â€” LiDAR front
TOPIC_SAFETY_LIDAR_REAR = 'safety/min_rear_dist'     # Float32 â€” LiDAR rear
TOPIC_SAFETY_LIDAR_LEFT = 'safety/min_left_dist'     # Float32 â€” LiDAR left
TOPIC_SAFETY_LIDAR_RIGHT = 'safety/min_right_dist'   # Float32 â€” LiDAR right


# =============================================================================
# 6. PHYSICAL DEFAULTS
# =============================================================================
# These are fallback values used when ROS parameters aren't provided.
# In normal operation, these are OVERRIDDEN by rover_params.yaml via
# the launch file. They exist here so nodes can start standalone for
# quick testing without a launch file.
#
# DO NOT tune these for your specific rover â€” tune rover_params.yaml instead.
# =============================================================================

DEFAULT_SERIAL_PORT = BRIDGE['serial_port']
DEFAULT_BAUD_RATE = BRIDGE['baud_rate']
DEFAULT_WHEEL_BASE = BRIDGE['wheel_base']
DEFAULT_DIST_SCALE = BRIDGE['dist_scale']

BATTERY_3S_MIN_V = PROTECTION.battery_empty_v
BATTERY_3S_MAX_V = PROTECTION.battery_full_v
BATTERY_3S_RANGE_V = BATTERY_3S_MAX_V - BATTERY_3S_MIN_V
