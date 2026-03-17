#!/usr/bin/env python3
"""
math_helpers.py — UGV02 Shared Math Utilities

PURPOSE:
========
Common math operations used by multiple nodes. Extracted here to eliminate
copy-paste duplication that leads to subtle inconsistencies.

FUNCTIONS PROVIDED:
===================
  yaw_from_quaternion()   — Extract heading from a ROS Quaternion message
  euler_to_quaternion()   — Convert (roll, pitch, yaw) to ROS Quaternion
  normalize_angle()       — Wrap any radian angle to [-π, π]
  angle_diff()            — Signed shortest angular distance (radians)
  angular_distance_deg()  — Unsigned shortest angular distance (degrees)
  quaternion_multiply()   — Hamilton product for frame rotation

PREVIOUSLY DUPLICATED IN:
=========================
  yaw_from_quaternion:   straight_test.py, square_test.py, mission_executor.py (inlined)
  euler_to_quaternion:   serial_bridge.py (as a class method)
  normalize_angle:       square_test.py (as standalone), mission_executor.py (inlined as atan2)
  angular_distance_deg:  laser_safety.py (as a class method)
  quaternion_multiply:   bno085_imu.py (as a class method)

USAGE:
======
    from ugv_bringup.utils.math_helpers import (
        yaw_from_quaternion, euler_to_quaternion, normalize_angle,
    )

Author: Daniel Nugroho
Date: February 2026
"""

import math
from geometry_msgs.msg import Quaternion


# =============================================================================
# QUATERNION ↔ EULER CONVERSIONS
# =============================================================================

def yaw_from_quaternion(q) -> float:
    """
    Extract yaw (heading) angle from a ROS Quaternion message.

    This is the standard formula for extracting the Z-axis rotation from
    a quaternion, assuming the robot operates in 2D (roll ≈ 0, pitch ≈ 0).

    For a general 3D orientation, this gives the yaw component of the
    intrinsic ZYX Euler decomposition.

    Args:
        q: A ROS geometry_msgs/Quaternion message (has .x, .y, .z, .w)
           OR any object with those four attributes.

    Returns:
        Yaw angle in radians, range [-π, π]
        Positive = counter-clockwise (left turn) in ROS convention.

    Example:
        odom_msg = ...  # nav_msgs/Odometry
        heading = yaw_from_quaternion(odom_msg.pose.pose.orientation)
    """
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Quaternion:
    """
    Convert Euler angles (roll, pitch, yaw) to a ROS Quaternion message.

    Uses the ZYX (yaw-pitch-roll) intrinsic rotation convention, which is
    standard in ROS (REP-103).

    For a 2D robot, typically called as:
        q = euler_to_quaternion(0.0, 0.0, heading)

    Args:
        roll:  Rotation around X-axis (radians). 0 for 2D robots.
        pitch: Rotation around Y-axis (radians). 0 for 2D robots.
        yaw:   Rotation around Z-axis (radians). This is the heading.

    Returns:
        geometry_msgs/Quaternion message with x, y, z, w fields.

    Example:
        q = euler_to_quaternion(0, 0, math.radians(45))  # 45° heading
    """
    # Pre-compute half-angle trig (used multiple times in the formula)
    cr = math.cos(roll / 2.0)
    sr = math.sin(roll / 2.0)
    cp = math.cos(pitch / 2.0)
    sp = math.sin(pitch / 2.0)
    cy = math.cos(yaw / 2.0)
    sy = math.sin(yaw / 2.0)

    return Quaternion(
        x=sr * cp * cy - cr * sp * sy,
        y=cr * sp * cy + sr * cp * sy,
        z=cr * cp * sy - sr * sp * cy,
        w=cr * cp * cy + sr * sp * sy,
    )


# =============================================================================
# ANGLE NORMALIZATION AND COMPARISON
# =============================================================================

def normalize_angle(angle: float) -> float:
    """
    Normalize any angle in radians to the range [-π, π].

    Uses atan2(sin, cos) for robust one-step normalization. This avoids
    the while-loop approach which can iterate many times for very large
    angles (e.g., accumulated heading after many rotations).

    Args:
        angle: Any angle in radians (can be outside [-π, π])

    Returns:
        Equivalent angle in [-π, π]

    Examples:
        normalize_angle(3 * math.pi)    → -π  (≈ -3.14159)
        normalize_angle(-4.0)           → ≈ 2.28
        normalize_angle(0.5)            → 0.5  (already in range)
    """
    return math.atan2(math.sin(angle), math.cos(angle))


def angle_diff(target: float, current: float) -> float:
    """
    Compute the signed shortest angular distance from current to target.

    Positive result = counter-clockwise rotation needed (left turn).
    Negative result = clockwise rotation needed (right turn).

    This correctly handles wrap-around at ±π. For example, going from
    +170° to -170° is a 20° clockwise turn, not a 340° counter-clockwise one.

    Args:
        target:  Target angle in radians
        current: Current angle in radians

    Returns:
        Signed angular distance in radians, range [-π, π]

    Example:
        # How far do I need to turn to reach 90° from current heading of 80°?
        delta = angle_diff(math.radians(90), math.radians(80))
        # delta ≈ 0.175 radians (≈ 10°, turn left)
    """
    return normalize_angle(target - current)


def angular_distance_deg(angle1_deg: float, angle2_deg: float) -> float:
    """
    Compute the unsigned shortest angular distance between two angles
    given in degrees. Handles the ±180° wrap-around correctly.

    This is primarily used by laser_safety.py for checking whether a
    LiDAR reading falls within a detection zone.

    Args:
        angle1_deg: First angle in degrees
        angle2_deg: Second angle in degrees

    Returns:
        Unsigned shortest distance in degrees, range [0, 180]

    Examples:
        angular_distance_deg(170, -170)  → 20  (not 340)
        angular_distance_deg(0, 90)      → 90
        angular_distance_deg(-45, 45)    → 90
    """
    diff = abs(angle1_deg - angle2_deg)
    return diff if diff <= 180.0 else 360.0 - diff


# =============================================================================
# QUATERNION ARITHMETIC
# =============================================================================

def quaternion_multiply(q1: tuple, q2: tuple) -> tuple:
    """
    Multiply two quaternions using the Hamilton product.

    Used to apply coordinate frame rotations. The primary use case is
    rotating the BNO085 IMU quaternion from sensor frame (Y-forward)
    to ROS frame (X-forward).

    IMPORTANT: Quaternion multiplication is NOT commutative.
      q1 * q2 ≠ q2 * q1
    The operation q1 * q2 applies rotation q1 TO orientation q2.

    Quaternion format: (x, y, z, w)
    This matches ROS convention and the BNO085 output format (i, j, k, real).

    Args:
        q1: First quaternion as tuple (x, y, z, w) — the rotation to apply
        q2: Second quaternion as tuple (x, y, z, w) — the orientation to rotate

    Returns:
        Product quaternion as tuple (x, y, z, w)

    Example:
        # Rotate a sensor quaternion by -90° around Z (mounting correction)
        angle = -math.pi / 2
        q_rot = (0.0, 0.0, math.sin(angle/2), math.cos(angle/2))
        q_sensor = (sx, sy, sz, sw)  # from BNO085
        q_ros = quaternion_multiply(q_rot, q_sensor)
    """
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2

    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,   # x
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,   # y
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,   # z
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,   # w
    )
