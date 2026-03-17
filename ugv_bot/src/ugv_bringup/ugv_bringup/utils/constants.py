#!/usr/bin/env python3
"""
constants.py â€” UGV02 Shared Constants (Single Source of Truth)

PURPOSE:
========
Every value that appears in more than one node lives HERE. Change it once,
every node picks it up on the next `colcon build`.

If you hardcode a value in an individual node file instead of importing it
from here, you are creating a future bug. Don't do it.

CATEGORIES:
===========
1. MOTION PROFILES   â€” How the rover moves (speeds, angular rates)
2. CONTROL PARAMS    â€” How precisely the rover stops (tolerances, decel zones)
3. TIMING            â€” Loop rates, settle times, timeouts
4. FRAME NAMES       â€” TF frame IDs (must match URDF, EKF, and SLAM configs)
5. TOPIC NAMES       â€” ROS 2 topic strings
6. PHYSICAL DEFAULTS â€” Fallback hardware values (overridden by rover_params.yaml)

USAGE:
======
    from ugv_bringup.utils.constants import (
        SPEED_FORWARD, ARC_LINEAR, ARC_ANGULAR,
        FRAME_BASE_LINK, TOPIC_CMD_VEL,
    )

NOTE ON ROS PARAMETERS vs CONSTANTS:
=====================================
Values that are tuned per-rover or per-surface (dist_scale, wheel_base,
covariances) belong in rover_params.yaml and are loaded as ROS parameters.

Values that define the *design* of the rover's behavior (motion profiles,
control tolerances, frame names) belong here. They change only when you
change the software design, not when you recalibrate.

Author: Daniel Nugroho
Date: February 2026
"""


# =============================================================================
# 1. MOTION PROFILES
# =============================================================================
# These define HOW the rover moves. Used by:
#   - wasd_teleop.py        (manual driving)
#   - mission_executor.py   (autonomous maneuvers)
#   - straight_test.py      (calibration â€” default drive_speed parameter)
#   - square_test.py        (calibration â€” default arc speeds)
#
# DESIGN RATIONALE:
#   ARC_LINEAR and ARC_ANGULAR are set so that the inner wheel always
#   rolls forward during turns. This prevents motor brownout on the
#   Waveshare UGV02 chassis, which draws too much current during pivot
#   turns (wheels spinning in opposite directions).
#
#   Inner wheel speed = ARC_LINEAR - ARC_ANGULAR = 0.1 (forward)
#   Outer wheel speed = ARC_LINEAR + ARC_ANGULAR = 0.3 (forward)
#
# WARNING:
#   If you increase ARC_ANGULAR above ARC_LINEAR, the inner wheel goes
#   negative (backward) and you get a pivot turn â€” expect brownout.
# =============================================================================

SPEED_FORWARD = 0.3     # m/s â€” straight line forward speed
SPEED_REVERSE = 0.3     # m/s â€” straight line backward speed (magnitude)
ARC_LINEAR = 0.15        # m/s â€” forward component during arc turns
ARC_ANGULAR = 0.10       # rad/s â€” angular component during arc turns
SPEED_PIVOT = 0.25       # rad/s â€” spin-in-place speed (Q/E keys in teleop)


# =============================================================================
# 2. CONTROL PARAMETERS (Mission Executor & Calibration Tests)
# =============================================================================
# These control the precision of "when to stop" during autonomous maneuvers.
# They do NOT affect teleop (which is direct human control).
#
# DRIVE tolerances determine how close the rover gets to the target distance
# before declaring "arrived". TURN tolerances do the same for heading.
#
# The SLOW_ZONE values create a deceleration ramp near the target to
# prevent overshoot. The rover drives at full speed until it enters the
# slow zone, then reduces speed for the final approach.
# =============================================================================

# --- Drive (straight line) ---
DRIVE_TOLERANCE = 0.03      # meters â€” stop within 3cm of target distance
DRIVE_SLOW_ZONE = 0.15      # meters â€” start decelerating 15cm before target
DRIVE_SLOW_SPEED = 0.10     # m/s â€” reduced speed in the deceleration zone

# --- Turn (arc) ---
TURN_TOLERANCE_DEG = 1.5    # degrees â€” stop within 2Â° of target heading
TURN_SLOW_ZONE_DEG = 90.0   # degrees â€” start decelerating 10Â° before target
TURN_SLOW_LINEAR = 0.05     # m/s â€” reduced forward speed in turn slow zone
TURN_SLOW_ANGULAR = 0.03    # rad/s â€” reduced angular speed in turn slow zone

# --- Timing ---
SETTLE_TIME = 0.25           # seconds â€” pause between consecutive commands
COMMAND_TIMEOUT = 60.0      # seconds â€” max time per command before aborting


# =============================================================================
# 3. TIMING
# =============================================================================
# Loop rates for the main control loop and command publisher.
# All motion nodes should use these to stay synchronized.
#
# 20 Hz matches the ESP32's expected command rate. Going higher wastes
# CPU on the Pi 5 with no benefit (the ESP32 won't process faster).
# Going lower causes jerky motion.
# =============================================================================

CONTROL_RATE_HZ = 20        # Hz â€” main control loop frequency
CMD_PUBLISH_RATE_HZ = 20    # Hz â€” cmd_vel publish rate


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

DEFAULT_SERIAL_PORT = '/dev/ttyAMA0'    # Pi 5 UART to ESP32
DEFAULT_BAUD_RATE = 115200              # ESP32 serial baud rate
DEFAULT_WHEEL_BASE = 0.185             # meters â€” distance between wheel centers
DEFAULT_DIST_SCALE = 0.001             # encoder ticks â†’ meters conversion


# =============================================================================
# 7. BATTERY MONITORING
# =============================================================================
# 3S Li-Ion pack parameters for state-of-charge estimation.
# Used by the dashboard and any future battery management logic.
# =============================================================================

BATTERY_3S_MIN_V = 9.0      # Volts â€” 3.0V/cell, pack considered empty
BATTERY_3S_MAX_V = 12.6     # Volts â€” 4.2V/cell, pack considered full
BATTERY_3S_RANGE_V = 3.6    # Volts â€” voltage swing from empty to full


# =============================================================================
# 8. VELOCITY RATE LIMITING (Acceleration/Deceleration Ramps)
# =============================================================================
# Applied universally in serial_bridge.py to ALL cmd_vel sources (teleop,
# mission_executor, square_test, straight_test, and eventually Nav2).
#
# Instead of jumping instantly from 0 to target speed, the motor command
# ramps up/down at a maximum rate. This:
#   - Reduces current spikes on motor start/stop (extends battery life)
#   - Reduces stress on the ESP32 H-bridge drivers
#   - Smooths odometry for better SLAM scan matching
#   - Prevents wheel slip on smooth surfaces
#
# At the control loop rate of 20 Hz (dt = 0.05s):
#   Linear:  max step per tick = 1.5 * 0.05 = 0.075 m/s
#            Time 0 -> 0.3 m/s = 4 ticks = 200ms
#   Angular: max step per tick = 3.0 * 0.05 = 0.150 rad/s
#            Time 0 -> 0.4 rad/s (pivot) = ~3 ticks = 133ms
#
# TUNING:
#   If teleop feels sluggish/laggy, INCREASE these values.
#   If you see wheel slip on hard starts, DECREASE these values.
#   If SLAM scan matching degrades on start/stop, DECREASE these values.
# =============================================================================

ACCEL_LIMIT_LINEAR = 0.5    # m/s^2 - max linear acceleration/deceleration
ACCEL_LIMIT_ANGULAR = 0.3   # rad/s^2 - max angular acceleration/deceleration
