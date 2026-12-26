#!/usr/bin/env python3
"""
square_test.py - UGV02 Square Drive Calibration Test (Arc Turn Version)

PURPOSE:
========
Drives the rover in a 1-meter square and measures how close it returns
to its starting position. This is the robotics equivalent of a surveyor's
TRAVERSE CLOSURE TEST.

The "closure error" tells you how accurate your odometry + EKF fusion is:
  - < 5 cm closure = excellent for a hobby rover
  - 5-15 cm closure = acceptable, needs calibration tuning
  - > 15 cm closure = something is wrong (dist_scale, wheel_base, IMU)

MOVEMENT STYLE:
===============
Uses ARC TURNS matching the WASD teleop settings:
  - Forward speed, arc speed and wheel offset default to the running profile.

Arc turns keep both wheels rolling forward, avoiding motor brownout.

SMOOTH MOTION:
==============
Both timers run at the configured controller rate.
  - The command publisher sends cmd_vel every tick.
  - The state machine updates the target velocities.

This ensures the ESP32 receives a steady stream of motor commands with no
gaps, matching the smooth behavior of wasd_teleop.

GEOMETRY:
=========
With a 40 cm turning radius, the path is a rounded square.
Each side = straight_run + arc. straight_run = side_length - turn_radius.

USAGE:
======
  # Default: left turns, EKF odometry, 1m square
  ros2 run ugv_bringup square_test

  # Right turns (compare asymmetry)
  ros2 run ugv_bringup square_test --ros-args -p turn_direction:=right

  # Raw wheel odometry (no EKF)
  ros2 run ugv_bringup square_test --ros-args -p use_ekf:=false

  # Bigger square (2m sides)
  ros2 run ugv_bringup square_test --ros-args -p side_length:=2.0

Author: Daniel Nugroho / Claude Advisor
Date: February 2026
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import time

# =============================================================================
# SHARED IMPORTS (Phase 1 refactor)
# =============================================================================
# yaw_from_quaternion and normalize_angle were previously defined locally
# in this file (14 lines total). Now imported from shared math_helpers.
# Motion constants replace hardcoded 0.3/0.2/0.1 parameter defaults.
from ugv_bringup.utils.math_helpers import yaw_from_quaternion, normalize_angle
from ugv_bringup.rover_config import ROVER_PARAMS
from ugv_bringup.utils.constants import (
    CONTROL_PERIOD,
    SPEED_FORWARD,              # Default drive speed (was hardcoded 0.3)
    ARC_LINEAR,                 # Default arc forward speed (was hardcoded 0.2)
    ARC_ANGULAR,                # Default arc angular speed (was hardcoded 0.1)
    TOPIC_CMD_VEL,              # 'cmd_vel'
    TOPIC_ODOM_FILTERED,        # '/odometry/filtered'
    TOPIC_ODOM_RAW,             # 'odom'
)


class SquareTest(Node):
    """
    Drives the rover in a square using arc turns (matching teleop).
    
    KEY DESIGN: Two separate timers for smooth motion.
      - cmd_timer publishes target velocities every tick.
      - state_timer updates those targets.
    
    The cmd_timer never stops publishing. This keeps the ESP32 fed with
    a continuous stream of commands — no gaps, no jitter, smooth motion.
    """
    
    def __init__(self):
        super().__init__('square_test')
        
        # =====================================================================
        # PARAMETERS
        # =====================================================================
        self.declare_parameter('side_length', 1.0)
        self.declare_parameter('drive_linear', SPEED_FORWARD)   # Was hardcoded 0.3
        self.declare_parameter('arc_linear', ARC_LINEAR)        # Was hardcoded 0.2
        self.declare_parameter('arc_angular', ARC_ANGULAR)      # Was hardcoded 0.1
        self.declare_parameter('turn_radius', 0.40)
        self.declare_parameter('turn_direction', 'left')
        self.declare_parameter('use_ekf', True)
        
        self.side_length = self.get_parameter('side_length').value
        self.drive_linear = self.get_parameter('drive_linear').value
        self.arc_linear = self.get_parameter('arc_linear').value
        self.arc_angular = self.get_parameter('arc_angular').value
        self.turn_radius = self.get_parameter('turn_radius').value
        self.use_ekf = self.get_parameter('use_ekf').value
        
        turn_dir_str = self.get_parameter('turn_direction').value.lower()
        self.turn_sign = -1.0 if turn_dir_str == 'right' else 1.0
        
        # Calculate straight segment length
        self.straight_run = self.side_length - self.turn_radius
        if self.straight_run <= 0:
            self.get_logger().error(
                f'Side length ({self.side_length}m) must be > turn radius ({self.turn_radius}m)!'
            )
            raise ValueError('Side length too short for turning radius')
        
        # =====================================================================
        # ROS PUBLISHERS AND SUBSCRIBERS
        # =====================================================================
        self.cmd_pub = self.create_publisher(Twist, TOPIC_CMD_VEL, 10)
        
        odom_topic = TOPIC_ODOM_FILTERED if self.use_ekf else TOPIC_ODOM_RAW
        self.odom_sub = self.create_subscription(
            Odometry, odom_topic, self.odom_callback, 10
        )
        
        self.raw_current_x = 0.0
        self.raw_current_y = 0.0
        if self.use_ekf:
            self.raw_odom_sub = self.create_subscription(
                Odometry, TOPIC_ODOM_RAW, self.raw_odom_callback, 10
            )
        
        # =====================================================================
        # VELOCITY TARGETS — updated by state machine, published by cmd_timer
        # =====================================================================
        self.cmd_linear = 0.0
        self.cmd_angular = 0.0
        
        # =====================================================================
        # STATE
        # =====================================================================
        self.state = 'WAITING'
        
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.got_odom = False
        
        self.start_x = 0.0
        self.start_y = 0.0
        self.start_yaw = 0.0
        self.raw_start_x = 0.0
        self.raw_start_y = 0.0
        
        self.current_side = 0
        self.total_sides = 4
        self.turns_done = 0
        
        self.drive_start_x = 0.0
        self.drive_start_y = 0.0
        self.target_yaw = 0.0
        
        self.pause_until = 0.0
        self.next_state = ''
        
        self.settings = ROVER_PARAMS['square_test']['ros__parameters']
        self.distance_tolerance = self.settings['distance_tolerance_m']
        self.angle_tolerance = self.settings['angle_tolerance_rad']
        
        self.corner_poses = []
        
        # =====================================================================
        # TWO TIMERS — the key to smooth motion
        # =====================================================================
        
        # Publish and update targets on separate timers at the same rate.
        self.cmd_timer = self.create_timer(CONTROL_PERIOD, self.publish_command)
        self.state_timer = self.create_timer(CONTROL_PERIOD, self.state_machine)
        
        # =====================================================================
        # STARTUP MESSAGE
        # =====================================================================
        direction = "LEFT (CCW)" if self.turn_sign > 0 else "RIGHT (CW)"
        odom_src = "EKF filtered" if self.use_ekf else "Raw wheel"
        
        self.get_logger().info('=' * 60)
        self.get_logger().info('  UGV02 SQUARE DRIVE CALIBRATION TEST')
        self.get_logger().info('  (Arc Turn Version - matches teleop)')
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'  Side length    : {self.side_length} m')
        self.get_logger().info(f'  Straight run   : {self.straight_run:.2f} m (per segment)')
        self.get_logger().info(f'  Turn radius    : {self.turn_radius} m')
        self.get_logger().info(f'  Drive speed    : lin={self.drive_linear} m/s')
        self.get_logger().info(f'  Arc speed      : lin={self.arc_linear}, offset={self.arc_angular} m/s')
        self.get_logger().info(f'  Turn direction : {direction}')
        self.get_logger().info(f'  Odometry source: {odom_src}')
        self.get_logger().info('')
        self.get_logger().info('  Sequence: STRAIGHT > ARC > STRAIGHT > ARC > ... (x4 each)')
        self.get_logger().info('')
        self.get_logger().info('  Waiting for odometry data...')
        self.get_logger().info('=' * 60)
    
    # =========================================================================
    # CALLBACKS
    # =========================================================================
    
    def odom_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        # yaw_from_quaternion imported from ugv_bringup.utils.math_helpers
        self.current_yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.got_odom = True
    
    def raw_odom_callback(self, msg):
        self.raw_current_x = msg.pose.pose.position.x
        self.raw_current_y = msg.pose.pose.position.y
    
    # =========================================================================
    # COMMAND PUBLISHER
    # =========================================================================
    
    def publish_command(self):
        """
        Publish current velocity targets at the controller rate.
        Always runs. Never skips. Keeps the ESP32 fed.
        """
        twist = Twist()
        twist.linear.x = self.cmd_linear
        twist.angular.z = self.cmd_angular
        self.cmd_pub.publish(twist)
    
    # =========================================================================
    # STATE MACHINE
    # =========================================================================
    
    def state_machine(self):
        """
        Decides what the velocity targets should be.
        Does NOT publish commands — that's publish_command()'s job.
        """
        
        # --- WAITING ---
        if self.state == 'WAITING':
            if self.got_odom:
                self.get_logger().info('')
                self.get_logger().info(f"Odometry received! Starting in {self.settings['countdown_s']:g} seconds...")
                self.get_logger().info('Mark the starting position with tape!')
                
                self.start_x = self.current_x
                self.start_y = self.current_y
                self.start_yaw = self.current_yaw
                self.raw_start_x = self.raw_current_x
                self.raw_start_y = self.raw_current_y
                
                self.get_logger().info(
                    f'Start pose: x={self.start_x:.4f}, y={self.start_y:.4f}, '
                    f'yaw={math.degrees(self.start_yaw):.1f} deg'
                )
                self.corner_poses.append(
                    (self.current_x, self.current_y, self.current_yaw)
                )
                
                self.pause_until = time.time() + self.settings['countdown_s']
                self.next_state = 'START_DRIVE'
                self.state = 'PAUSING'
            return
        
        # --- PAUSING ---
        if self.state == 'PAUSING':
            # Targets are 0.0 — cmd_timer publishes stop continuously
            self.cmd_linear = 0.0
            self.cmd_angular = 0.0
            if time.time() >= self.pause_until:
                self.state = self.next_state
            return
        
        # --- START_DRIVE ---
        if self.state == 'START_DRIVE':
            self.drive_start_x = self.current_x
            self.drive_start_y = self.current_y
            
            side_num = self.current_side + 1
            self.get_logger().info(
                f'--- Side {side_num}/4: Driving {self.straight_run:.2f}m straight ---'
            )
            
            # Set velocity targets — cmd_timer starts publishing immediately
            self.cmd_linear = self.drive_linear
            self.cmd_angular = 0.0
            self.state = 'DRIVING'
            return
        
        # --- DRIVING ---
        if self.state == 'DRIVING':
            dx = self.current_x - self.drive_start_x
            dy = self.current_y - self.drive_start_y
            distance_traveled = math.sqrt(dx * dx + dy * dy)
            remaining = self.straight_run - distance_traveled
            
            if remaining <= self.distance_tolerance:
                # Stop and pause before turning
                self.cmd_linear = 0.0
                self.cmd_angular = 0.0
                
                self.get_logger().info(
                    f'  Reached target! Traveled: {distance_traveled:.4f}m'
                )
                self.get_logger().info(
                    f'  Pose: x={self.current_x:.4f}, y={self.current_y:.4f}, '
                    f'yaw={math.degrees(self.current_yaw):.1f} deg'
                )
                
                self.pause_until = time.time() + self.settings['settle_s']
                self.next_state = 'START_TURN'
                self.state = 'PAUSING'
            # Otherwise cmd_linear stays at drive_linear (already set)
            return
        
        # --- START_TURN ---
        if self.state == 'START_TURN':
            # normalize_angle imported from ugv_bringup.utils.math_helpers
            self.target_yaw = normalize_angle(
                self.current_yaw + self.turn_sign * (math.pi / 2.0)
            )
            
            self.turns_done += 1
            direction = "left" if self.turn_sign > 0 else "right"
            self.get_logger().info(
                f'--- Arc turn {self.turns_done}/4: 90 deg {direction} '
                f'(target heading: {math.degrees(self.target_yaw):.1f} deg) ---'
            )
            
            # Set arc turn velocities — cmd_timer starts publishing immediately
            self.cmd_linear = self.arc_linear
            self.cmd_angular = self.turn_sign * self.arc_angular
            self.state = 'ARC_TURNING'
            return
        
        # --- ARC_TURNING ---
        if self.state == 'ARC_TURNING':
            yaw_error = normalize_angle(self.target_yaw - self.current_yaw)
            
            if abs(yaw_error) <= self.angle_tolerance:
                # Turn complete — stop
                self.cmd_linear = 0.0
                self.cmd_angular = 0.0
                
                self.get_logger().info(
                    f'  Turn complete! Heading: {math.degrees(self.current_yaw):.1f} deg '
                    f'(error: {math.degrees(yaw_error):.1f} deg)'
                )
                
                self.corner_poses.append(
                    (self.current_x, self.current_y, self.current_yaw)
                )
                
                self.current_side += 1
                
                if self.current_side >= self.total_sides:
                    # All done
                    self.pause_until = time.time() + self.settings['finish_settle_s']
                    self.next_state = 'DONE'
                    self.state = 'PAUSING'
                else:
                    # Next straight segment
                    self.pause_until = time.time() + self.settings['settle_s']
                    self.next_state = 'START_DRIVE'
                    self.state = 'PAUSING'
            # Otherwise arc velocities stay as set (cmd_timer keeps publishing)
            return
        
        # --- DONE ---
        if self.state == 'DONE':
            self.cmd_linear = 0.0
            self.cmd_angular = 0.0
            self.report_results()
            self.state = 'SHUTDOWN'
            return
        
        # --- SHUTDOWN ---
        # Targets are 0.0 — cmd_timer keeps publishing stop
    
    # =========================================================================
    # RESULTS REPORTING
    # =========================================================================
    
    def report_results(self):
        dx = self.current_x - self.start_x
        dy = self.current_y - self.start_y
        closure_distance = math.sqrt(dx * dx + dy * dy)
        yaw_error = normalize_angle(self.current_yaw - self.start_yaw)
        
        arc_length = self.turn_radius * (math.pi / 2.0)
        total_distance = (self.straight_run * 4) + (arc_length * 4)
        
        if closure_distance > 0.001:
            ratio_n = total_distance / closure_distance
        else:
            ratio_n = float('inf')
        
        raw_dx = self.raw_current_x - self.raw_start_x
        raw_dy = self.raw_current_y - self.raw_start_y
        raw_closure = math.sqrt(raw_dx * raw_dx + raw_dy * raw_dy)
        
        self.get_logger().info('')
        self.get_logger().info('=' * 60)
        self.get_logger().info('  SQUARE DRIVE TEST - CLOSURE REPORT')
        self.get_logger().info('=' * 60)
        self.get_logger().info('')
        self.get_logger().info(f'  Square side length   : {self.side_length:.2f} m')
        self.get_logger().info(f'  Straight per segment : {self.straight_run:.2f} m')
        self.get_logger().info(f'  Arc per turn         : {arc_length:.2f} m')
        self.get_logger().info(f'  Total path length    : {total_distance:.2f} m')
        self.get_logger().info('')
        
        self.get_logger().info('  --- EKF-FILTERED RESULTS ---')
        self.get_logger().info(f'  Start position : ({self.start_x:.4f}, {self.start_y:.4f})')
        self.get_logger().info(f'  Final position : ({self.current_x:.4f}, {self.current_y:.4f})')
        self.get_logger().info(f'  Closure error  : {closure_distance:.4f} m ({closure_distance*100:.1f} cm)')
        self.get_logger().info(f'  Closure ratio  : 1:{ratio_n:.0f}')
        self.get_logger().info(f'  Heading error  : {math.degrees(yaw_error):.2f} deg')
        self.get_logger().info(f'  Error dX       : {dx:.4f} m ({dx*100:.1f} cm)')
        self.get_logger().info(f'  Error dY       : {dy:.4f} m ({dy*100:.1f} cm)')
        
        if self.use_ekf:
            self.get_logger().info('')
            self.get_logger().info('  --- RAW ODOMETRY (comparison) ---')
            self.get_logger().info(f'  Raw closure    : {raw_closure:.4f} m ({raw_closure*100:.1f} cm)')
        
        self.get_logger().info('')
        self.get_logger().info('  --- CORNER POSITIONS ---')
        for i, (cx, cy, cyaw) in enumerate(self.corner_poses):
            label = "START    " if i == 0 else f"Corner {i} "
            self.get_logger().info(
                f'  {label}: ({cx:.4f}, {cy:.4f}) @ {math.degrees(cyaw):.1f} deg'
            )
        self.get_logger().info(
            f'  FINAL    : ({self.current_x:.4f}, {self.current_y:.4f}) '
            f'@ {math.degrees(self.current_yaw):.1f} deg'
        )
        
        self.get_logger().info('')
        self.get_logger().info('  --- ASSESSMENT ---')
        if closure_distance < 0.05:
            self.get_logger().info(
                '  EXCELLENT - Closure < 5 cm. Calibration is solid.'
            )
        elif closure_distance < 0.15:
            self.get_logger().info(
                '  ACCEPTABLE - Closure 5-15 cm. Consider tuning:'
            )
            self.get_logger().info('    - wheel_base parameter in serial_bridge')
            self.get_logger().info('    - dist_scale parameter')
            self.get_logger().info('    - EKF covariance values')
        else:
            self.get_logger().info(
                '  POOR - Closure > 15 cm. Likely issues:'
            )
            self.get_logger().info('    - Wheel slip (test on grippier surface)')
            self.get_logger().info('    - dist_scale is wrong')
            self.get_logger().info('    - wheel_base is wrong')
            self.get_logger().info('    - IMU magnetic interference')
        
        if abs(math.degrees(yaw_error)) > 5.0:
            self.get_logger().info('')
            self.get_logger().info(
                f'  WARNING: Heading drift of {math.degrees(yaw_error):.1f} deg '
                f'after 360 deg total rotation.'
            )
            self.get_logger().info(
                '    Check IMU calibration or wheel_base value.'
            )
        
        self.get_logger().info('')
        self.get_logger().info('=' * 60)
        self.get_logger().info('  Test complete. Ctrl+C to exit.')
        self.get_logger().info('=' * 60)


def main(args=None):
    rclpy.init(args=args)
    node = SquareTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_linear = 0.0
        node.cmd_angular = 0.0
        node.publish_command()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
