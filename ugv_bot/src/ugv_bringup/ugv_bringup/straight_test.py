#!/usr/bin/env python3
"""
straight_test.py - UGV02 Straight Line Odometry Calibration Test

PURPOSE:
========
Drives the rover in a straight line for a specified distance (default 1.0m)
and reports what the odometry thinks happened. You then measure the actual
distance with a tape measure and compare.

This is the most fundamental calibration test:
  - If odometry says 1.0m but tape says 0.85m -> dist_scale is too high
  - If odometry says 1.0m but tape says 1.2m  -> dist_scale is too low

CORRECTION FORMULA:
===================
  new_dist_scale = current_dist_scale x (actual_distance / reported_distance)

SMOOTH MOTION:
==============
Both timers run at the configured controller rate.
  - The command publisher sends cmd_vel every tick.
  - The state machine updates the target velocities.

This ensures the ESP32 receives a steady stream of motor commands with no
gaps, matching the smooth behavior of wasd_teleop.

USAGE:
======
  # Drive forward 1 meter (default)
  ros2 run ugv_bringup straight_test

  # Drive forward 2 meters
  ros2 run ugv_bringup straight_test --ros-args -p target_distance:=2.0

  # Drive backward 1 meter
  ros2 run ugv_bringup straight_test --ros-args -p target_distance:=-1.0

  # Change speed
  ros2 run ugv_bringup straight_test --ros-args -p drive_speed:=0.25

  # Use raw odometry instead of EKF
  ros2 run ugv_bringup straight_test --ros-args -p use_ekf:=false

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
# yaw_from_quaternion was previously defined locally in this file (5 lines).
# Now imported from shared math_helpers to eliminate duplication.
# SPEED_FORWARD replaces the hardcoded 0.3 default for drive_speed parameter.
# Topic constants prevent typo-induced silent failures.
from ugv_bringup.utils.math_helpers import yaw_from_quaternion
from ugv_bringup.rover_config import ROVER_PARAMS
from ugv_bringup.utils.constants import (
    CONTROL_PERIOD, SPEED_REVERSE,
    SPEED_FORWARD,              # Default drive speed (was hardcoded 0.3)
    TOPIC_CMD_VEL,              # 'cmd_vel'
    TOPIC_ODOM_FILTERED,        # '/odometry/filtered'
    TOPIC_ODOM_RAW,             # 'odom'
)


class StraightTest(Node):
    """
    Drives the rover in a straight line for a specified distance.
    
    KEY DESIGN: Two separate timers for smooth motion.
      - cmd_timer publishes target velocities every tick.
      - state_timer updates those targets.
    
    The cmd_timer never stops publishing. When the robot should be stopped,
    it publishes (0.0, 0.0). This matches wasd_teleop's pattern and keeps
    the ESP32 fed with continuous commands.
    """
    
    def __init__(self):
        super().__init__('straight_test')
        
        # =====================================================================
        # PARAMETERS
        # =====================================================================
        self.declare_parameter('target_distance', 1.0)
        self.target_distance = self.get_parameter('target_distance').value
        self.declare_parameter('drive_speed', SPEED_REVERSE if self.target_distance < 0 else SPEED_FORWARD)
        self.declare_parameter('use_ekf', True)
        self.drive_speed = self.get_parameter('drive_speed').value
        self.use_ekf = self.get_parameter('use_ekf').value
        
        if self.target_distance < 0:
            self.direction = -1.0
            self.target_abs = abs(self.target_distance)
        else:
            self.direction = 1.0
            self.target_abs = self.target_distance
        
        self.settings = ROVER_PARAMS['straight_test']['ros__parameters']
        self.distance_tolerance = self.settings['distance_tolerance_m']
        
        # =====================================================================
        # ROS PUBLISHERS AND SUBSCRIBERS
        # =====================================================================
        self.cmd_pub = self.create_publisher(Twist, TOPIC_CMD_VEL, 10)
        
        odom_topic = TOPIC_ODOM_FILTERED if self.use_ekf else TOPIC_ODOM_RAW
        self.odom_sub = self.create_subscription(
            Odometry, odom_topic, self.odom_callback, 10
        )
        
        self.raw_x = 0.0
        self.raw_y = 0.0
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
        self.countdown_until = 0.0
        
        # =====================================================================
        # TWO TIMERS — the key to smooth motion
        # =====================================================================
        
        # Publish and update targets on separate timers at the same rate.
        self.cmd_timer = self.create_timer(CONTROL_PERIOD, self.publish_command)
        self.state_timer = self.create_timer(CONTROL_PERIOD, self.state_machine)
        
        # =====================================================================
        # STARTUP MESSAGE
        # =====================================================================
        dir_text = "FORWARD" if self.direction > 0 else "BACKWARD"
        odom_src = "EKF filtered" if self.use_ekf else "Raw wheel"
        
        self.get_logger().info('=' * 60)
        self.get_logger().info('  UGV02 STRAIGHT LINE CALIBRATION TEST')
        self.get_logger().info('=' * 60)
        self.get_logger().info(f'  Target distance : {self.target_abs:.2f} m {dir_text}')
        self.get_logger().info(f'  Drive speed     : {self.drive_speed} m/s')
        self.get_logger().info(f'  Odometry source : {odom_src}')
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
        self.raw_x = msg.pose.pose.position.x
        self.raw_y = msg.pose.pose.position.y
    
    # =========================================================================
    # COMMAND PUBLISHER
    # =========================================================================
    
    def publish_command(self):
        """
        Publish current velocity targets to cmd_vel at the controller rate.
        
        This runs independently of the state machine and ALWAYS publishes,
        even when the robot is stopped (publishes 0.0, 0.0). This keeps
        the ESP32 fed with a continuous stream of commands — no gaps,
        no jitter, smooth motion.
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
        
        if self.state == 'WAITING':
            if self.got_odom:
                self.start_x = self.current_x
                self.start_y = self.current_y
                self.start_yaw = self.current_yaw
                self.raw_start_x = self.raw_x
                self.raw_start_y = self.raw_y
                
                dir_text = "FORWARD" if self.direction > 0 else "BACKWARD"
                self.get_logger().info('')
                self.get_logger().info('Odometry received!')
                self.get_logger().info(f'Mark the starting position with tape.')
                self.get_logger().info(
                    f"Driving {self.target_abs:.2f}m {dir_text} in {self.settings['countdown_s']:g} seconds...")
                self.get_logger().info(
                    f'Start pose: x={self.start_x:.4f}, y={self.start_y:.4f}, '
                    f'yaw={math.degrees(self.start_yaw):.1f} deg'
                )
                self.countdown_until = time.time() + self.settings['countdown_s']
                self.state = 'COUNTDOWN'
            return
        
        if self.state == 'COUNTDOWN':
            # cmd_linear/angular stay 0.0 — robot stays stopped
            if time.time() >= self.countdown_until:
                self.get_logger().info('Driving...')
                # Just update the targets — cmd_timer does the publishing
                self.cmd_linear = self.direction * self.drive_speed
                self.cmd_angular = 0.0
                self.state = 'DRIVING'
            return
        
        if self.state == 'DRIVING':
            dx = self.current_x - self.start_x
            dy = self.current_y - self.start_y
            distance_traveled = math.sqrt(dx * dx + dy * dy)
            remaining = self.target_abs - distance_traveled
            
            if remaining <= self.distance_tolerance:
                # Stop — just set targets to zero
                self.cmd_linear = 0.0
                self.cmd_angular = 0.0
                self.report_results(distance_traveled)
                self.state = 'DONE'
            # Otherwise cmd_linear stays at drive_speed (already set)
            return
        
        # DONE: targets already 0.0, cmd_timer keeps publishing stop
    
    # =========================================================================
    # RESULTS
    # =========================================================================
    
    def report_results(self, distance_traveled):
        dx = self.current_x - self.start_x
        dy = self.current_y - self.start_y
        yaw_drift = math.degrees(self.current_yaw - self.start_yaw)
        
        raw_dx = self.raw_x - self.raw_start_x
        raw_dy = self.raw_y - self.raw_start_y
        raw_distance = math.sqrt(raw_dx * raw_dx + raw_dy * raw_dy)
        
        self.get_logger().info('')
        self.get_logger().info('=' * 60)
        self.get_logger().info('  STRAIGHT LINE TEST - RESULTS')
        self.get_logger().info('=' * 60)
        self.get_logger().info('')
        self.get_logger().info(f'  Target distance     : {self.target_abs:.2f} m')
        self.get_logger().info(f'  Odometry distance   : {distance_traveled:.4f} m')
        self.get_logger().info('')
        self.get_logger().info(f'  Start  : ({self.start_x:.4f}, {self.start_y:.4f})')
        self.get_logger().info(f'  Finish : ({self.current_x:.4f}, {self.current_y:.4f})')
        self.get_logger().info(f'  dX     : {dx:.4f} m')
        self.get_logger().info(f'  dY     : {dy:.4f} m')
        self.get_logger().info(f'  Heading drift : {yaw_drift:.2f} deg (should be ~0)')
        
        if self.use_ekf:
            self.get_logger().info('')
            self.get_logger().info(f'  Raw odom distance : {raw_distance:.4f} m')
        
        self.get_logger().info('')
        self.get_logger().info('  NOW MEASURE THE ACTUAL DISTANCE WITH A TAPE MEASURE.')
        self.get_logger().info('')
        self.get_logger().info('  Calibration formula:')
        self.get_logger().info('    new_dist_scale = current_dist_scale x (actual / reported)')
        self.get_logger().info(f'    new_dist_scale = current_dist_scale x (actual / {distance_traveled:.4f})')
        self.get_logger().info('')
        self.get_logger().info('=' * 60)
        self.get_logger().info('  Test complete. Ctrl+C to exit.')
        self.get_logger().info('=' * 60)


def main(args=None):
    rclpy.init(args=args)
    node = StraightTest()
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
