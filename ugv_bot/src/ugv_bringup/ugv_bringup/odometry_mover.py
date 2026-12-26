#!/usr/bin/env python3
"""
Odometry-based movement commands.
Monitors actual position from odometry feedback.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import time
from ugv_bringup.rover_config import ROVER_PARAMS
from ugv_bringup.utils.constants import CONTROL_RATE_HZ

SETTINGS = ROVER_PARAMS['odometry_mover']['ros__parameters']

class OdometryMover(Node):
    def __init__(self):
        super().__init__('odometry_mover')
        
        # Publishers and subscribers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odometry/filtered',  # Your EKF output topic
            self.odom_callback,
            10
        )
        
        # State
        self.current_pose = None
        self.start_pose = None
        
        # Movement parameters
        self.linear_speed = SETTINGS['linear_speed']
        self.angular_speed = SETTINGS['angular_speed']
        
        self.get_logger().info("Odometry-based mover initialized")
    
    def odom_callback(self, msg):
        """Store current odometry."""
        self.current_pose = msg.pose.pose
    
    def wait_for_odometry(self, timeout=SETTINGS['odom_wait_s']):
        """Wait until we receive odometry data."""
        self.get_logger().info("Waiting for odometry...")
        start = time.time()
        
        while self.current_pose is None:
            if time.time() - start > timeout:
                self.get_logger().error("Timeout waiting for odometry!")
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
        
        self.get_logger().info("Odometry received")
        return True
    
    def get_yaw_from_quaternion(self, quat):
        """
        Convert quaternion to yaw angle.
        
        Args:
            quat: geometry_msgs/Quaternion
            
        Returns:
            Yaw angle in radians
        """
        # Extract yaw from quaternion
        siny_cosp = 2 * (quat.w * quat.z + quat.x * quat.y)
        cosy_cosp = 1 - 2 * (quat.y * quat.y + quat.z * quat.z)
        return math.atan2(siny_cosp, cosy_cosp)
    
    def move_forward(self, distance, tolerance=SETTINGS['distance_tolerance_m']):
        """
        Move forward a specific distance using odometry feedback.
        
        Args:
            distance: Distance to move in meters (positive = forward)
            tolerance: Acceptable error in meters
            
        Returns:
            True if successful, False if failed
        """
        if not self.wait_for_odometry():
            return False
        
        # Record starting position
        start_x = self.current_pose.position.x
        start_y = self.current_pose.position.y
        
        self.get_logger().info(
            f"Moving {distance}m forward from "
            f"({start_x:.3f}, {start_y:.3f})"
        )
        
        cmd = Twist()
        rate = self.create_rate(CONTROL_RATE_HZ)
        
        max_duration = abs(distance) / self.linear_speed * SETTINGS['timeout_factor']
        start_time = time.time()
        
        while True:
            # Calculate distance traveled
            dx = self.current_pose.position.x - start_x
            dy = self.current_pose.position.y - start_y
            distance_traveled = math.sqrt(dx**2 + dy**2)
            
            # Check if we've reached target
            error = abs(distance) - distance_traveled
            
            if error < tolerance:
                self.get_logger().info(
                    f"Target reached! Traveled {distance_traveled:.3f}m"
                )
                break
            
            # Timeout check
            if time.time() - start_time > max_duration:
                self.get_logger().warn(
                    f"Timeout! Only traveled {distance_traveled:.3f}m"
                )
                break
            
            # Set velocity (slow down as we approach target)
            if error < SETTINGS['slow_zone_m']:
                speed = self.linear_speed * SETTINGS['slow_fraction']
            else:
                speed = self.linear_speed
            
            cmd.linear.x = speed if distance > 0 else -speed
            cmd.angular.z = 0.0
            self.cmd_pub.publish(cmd)
            
            # Spin to process odometry callbacks
            rclpy.spin_once(self, timeout_sec=0.0)
            
            try:
                rate.sleep()
            except:
                pass
        
        # Stop
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)
        
        # Final position
        final_x = self.current_pose.position.x
        final_y = self.current_pose.position.y
        actual_distance = math.sqrt(
            (final_x - start_x)**2 + (final_y - start_y)**2
        )
        
        self.get_logger().info(
            f"Final position: ({final_x:.3f}, {final_y:.3f})"
        )
        self.get_logger().info(
            f"Requested: {distance:.3f}m, Actual: {actual_distance:.3f}m, "
            f"Error: {(actual_distance - abs(distance))*100:.1f}cm"
        )
        
        return True
    
    def turn_angle(self, angle_degrees, tolerance=SETTINGS['angle_tolerance_deg']):
        """
        Turn by a specific angle using odometry feedback.
        
        Args:
            angle_degrees: Angle to turn in degrees (positive = CCW/left)
            tolerance: Acceptable error in degrees
            
        Returns:
            True if successful, False if failed
        """
        if not self.wait_for_odometry():
            return False
        
        # Record starting orientation
        start_yaw = self.get_yaw_from_quaternion(self.current_pose.orientation)
        target_yaw = start_yaw + math.radians(angle_degrees)
        
        # Normalize to [-pi, pi]
        target_yaw = math.atan2(math.sin(target_yaw), math.cos(target_yaw))
        
        self.get_logger().info(
            f"Turning {angle_degrees}° (from {math.degrees(start_yaw):.1f}° "
            f"to {math.degrees(target_yaw):.1f}°)"
        )
        
        cmd = Twist()
        rate = self.create_rate(CONTROL_RATE_HZ)
        
        max_duration = abs(angle_degrees) / math.degrees(self.angular_speed) * SETTINGS['timeout_factor']
        start_time = time.time()
        
        while True:
            current_yaw = self.get_yaw_from_quaternion(
                self.current_pose.orientation
            )
            
            # Calculate angular error
            error = target_yaw - current_yaw
            # Normalize to [-pi, pi]
            error = math.atan2(math.sin(error), math.cos(error))
            
            error_degrees = abs(math.degrees(error))
            
            if error_degrees < tolerance:
                self.get_logger().info(
                    f"Target reached! Current: {math.degrees(current_yaw):.1f}°"
                )
                break
            
            if time.time() - start_time > max_duration:
                self.get_logger().warn(
                    f"Timeout! Error: {error_degrees:.1f}°"
                )
                break
            
            # Set angular velocity (slow down near target)
            if error_degrees < SETTINGS['slow_zone_deg']:
                speed = self.angular_speed * SETTINGS['slow_fraction']
            else:
                speed = self.angular_speed
            
            cmd.linear.x = 0.0
            cmd.angular.z = speed if error > 0 else -speed
            self.cmd_pub.publish(cmd)
            
            rclpy.spin_once(self, timeout_sec=0.0)
            
            try:
                rate.sleep()
            except:
                pass
        
        # Stop
        cmd.linear.x = 0.0
        cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)
        
        final_yaw = self.get_yaw_from_quaternion(self.current_pose.orientation)
        actual_turn = math.degrees(final_yaw - start_yaw)
        
        self.get_logger().info(
            f"Requested: {angle_degrees:.1f}°, Actual: {actual_turn:.1f}°, "
            f"Error: {(actual_turn - angle_degrees):.1f}°"
        )
        
        return True

def main(args=None):
    rclpy.init(args=args)
    
    node = OdometryMover()
    
    try:
        # Example: Drive a 1m square
        input("Press Enter to start square test...")
        
        for i in range(4):
            node.get_logger().info(f"=== Side {i+1}/4 ===")
            
            # Move forward 1 meter
            node.move_forward(1.0)
            time.sleep(1.0)
            
            # Turn left 90 degrees
            node.turn_angle(90)
            time.sleep(1.0)
        
        node.get_logger().info("Square complete!")
        
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
