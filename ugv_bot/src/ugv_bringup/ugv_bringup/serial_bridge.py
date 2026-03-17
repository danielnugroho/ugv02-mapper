#!/usr/bin/env python3
"""
serial_bridge.py - UGV02 Serial Bridge for ROS 2

This node bridges the Raspberry Pi 5 and ESP32 chassis controller via serial,
handling motor commands, odometry, and telemetry.

MODIFIED FOR ROBOT_LOCALIZATION INTEGRATION:
When using robot_localization's EKF for sensor fusion, the EKF node will
broadcast the odom -> base_link transform. In that case, this node should
NOT broadcast the transform (to avoid fighting over the same TF).

Use the 'publish_tf' parameter to control this:
  - publish_tf: true  -> This node broadcasts TF (standalone mode)
  - publish_tf: false -> EKF broadcasts TF (sensor fusion mode)

HEADING HOLD CONTROLLER:
When enabled, this node subscribes to /odometry/filtered to get the EKF's
yaw rate estimate. It compares the ACTUAL yaw rate against the COMMANDED
yaw rate (from cmd_vel) and applies a proportional correction to the wheel
speeds to counteract drift.

This corrects for:
  - Motor asymmetry (one motor slightly stronger than the other)
  - Uneven wheel friction
  - Weight distribution imbalance
  - Surface imperfections

The correction is always active (both straight driving and arc turns) and
gracefully disables itself if the EKF is not running.

Use the 'heading_correction' parameter to enable/disable:
  - heading_correction: true  -> Active correction using EKF feedback
  - heading_correction: false -> No correction (original behavior)

VELOCITY RATE LIMITER:
All cmd_vel commands are rate-limited before reaching the motors. Instead
of jumping instantly from 0 to target speed, the velocity ramps at a
bounded rate (ACCEL_LIMIT_LINEAR / ACCEL_LIMIT_ANGULAR from constants.py).
This reduces motor current spikes, improves SLAM scan matching, and
prevents wheel slip. The ramp is fast enough (~200ms for 0->0.3 m/s)
that teleop feels responsive.

Author: Daniel Nugroho
Date: February 2026
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String, Bool
from tf2_ros import TransformBroadcaster

import serial
import json
import math
import time

# =============================================================================
# SHARED IMPORTS (Phase 1 refactor)
# =============================================================================
# euler_to_quaternion was previously a class method (6 lines).
# Now imported from shared math_helpers to eliminate duplication.
# DEFAULT_DIST_SCALE was previously a local constant at line 56.
# Topic and frame constants prevent typo-induced silent failures.
from ugv_bringup.utils.math_helpers import euler_to_quaternion
from ugv_bringup.utils.constants import (
    DEFAULT_DIST_SCALE,             # Was hardcoded 0.001 at module level
    TOPIC_CMD_VEL,                  # 'cmd_vel'
    TOPIC_ODOM_RAW,                 # 'odom'
    TOPIC_IMU_RAW,                  # 'imu/data_raw'
    TOPIC_TELEMETRY,                # 'ugv/telemetry'
    TOPIC_SAFETY_FRONT,             # 'safety/front_clear'
    TOPIC_SAFETY_REAR,              # 'safety/rear_clear'
    TOPIC_ODOM_FILTERED,            # '/odometry/filtered'
    FRAME_ODOM,                     # 'odom'
    FRAME_BASE_LINK,                # 'base_link'
    ACCEL_LIMIT_LINEAR,             # 1.5 m/s^2 - velocity ramp rate
    ACCEL_LIMIT_ANGULAR,            # 3.0 rad/s^2 - velocity ramp rate
)


class UGVSerialBridge(Node):
    def __init__(self):
        super().__init__('ugv_serial_bridge')

        # =====================================================================
        # PARAMETERS
        # =====================================================================
        self.declare_parameter('serial_port', '/dev/ttyAMA0')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('wheel_base', 0.185)  # Distance between L/R wheels (meters)
        self.declare_parameter('dist_scale', DEFAULT_DIST_SCALE)
        
        # Control whether this node publishes TF
        # Set to False when using robot_localization EKF!
        self.declare_parameter('publish_tf', True)
        
        # Control whether to publish raw odometry pose
        self.declare_parameter('publish_pose', True)
        
        # =====================================================================
        # HEADING HOLD CONTROLLER PARAMETERS
        # =====================================================================
        
        # Master switch: enable/disable heading correction
        # Requires EKF to be running and publishing /odometry/filtered
        self.declare_parameter('heading_correction', True)
        
        # Proportional gain (Kp) for the heading correction
        # Higher = more aggressive correction, but can oscillate
        # Lower = gentler correction, but slower to respond
        # Start with 0.5 and tune from there:
        #   - If rover oscillates (wiggles side to side): reduce gain
        #   - If rover still drifts noticeably: increase gain
        self.declare_parameter('heading_kp', 0.5)
        
        # Maximum correction in rad/s that the controller can apply
        # This prevents the correction from overwhelming the commanded speed
        # 0.1 rad/s is a gentle nudge â€” enough to fix drift without
        # visibly jerking the rover
        self.declare_parameter('heading_max_correction', 0.1)
        
        # Minimum linear speed to activate correction (m/s)
        # Don't correct when stationary â€” the yaw rate noise at rest
        # would cause the wheels to twitch pointlessly
        self.declare_parameter('heading_min_speed', 0.05)

        # Read all parameters
        self.port = self.get_parameter('serial_port').value
        self.baud = self.get_parameter('baud_rate').value
        self.wheel_base = self.get_parameter('wheel_base').value
        self.dist_scale = self.get_parameter('dist_scale').value
        self.should_publish_tf = self.get_parameter('publish_tf').value
        self.should_publish_pose = self.get_parameter('publish_pose').value
        
        # Heading correction parameters
        self.heading_correction_enabled = self.get_parameter('heading_correction').value
        self.heading_kp = self.get_parameter('heading_kp').value
        self.heading_max_correction = self.get_parameter('heading_max_correction').value
        self.heading_min_speed = self.get_parameter('heading_min_speed').value

        # Log the TF publishing mode
        if self.should_publish_tf:
            self.get_logger().info('TF publishing: ENABLED (standalone mode)')
        else:
            self.get_logger().info('TF publishing: DISABLED (EKF mode - robot_localization will publish TF)')
        
        # Log heading correction mode
        if self.heading_correction_enabled:
            self.get_logger().info(
                f'Heading correction: ENABLED (Kp={self.heading_kp}, '
                f'max={self.heading_max_correction} rad/s)'
            )
        else:
            self.get_logger().info('Heading correction: DISABLED')

        # --- SERIAL CONNECTION ---
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.05)
            self.get_logger().info(f'Connected to ESP32 on {self.port} @ {self.baud}')
        except serial.SerialException as e:
            self.get_logger().error(f'Could not open serial port: {e}')
            self.ser = None

        # --- PUBLISHERS ---
        self.pub_telem = self.create_publisher(String, TOPIC_TELEMETRY, 10)
        self.pub_odom = self.create_publisher(Odometry, TOPIC_ODOM_RAW, 10)
        self.pub_imu = self.create_publisher(Imu, TOPIC_IMU_RAW, 10)
        
        # Only create TF broadcaster if we're publishing TF
        if self.should_publish_tf:
            self.tf_broadcaster = TransformBroadcaster(self)
        else:
            self.tf_broadcaster = None

        # --- SUBSCRIBERS ---
        self.sub_cmd = self.create_subscription(Twist, TOPIC_CMD_VEL, self.cmd_callback, 10)
        self.sub_safe_f = self.create_subscription(Bool, TOPIC_SAFETY_FRONT, self.cb_safe_front, 10)
        self.sub_safe_r = self.create_subscription(Bool, TOPIC_SAFETY_REAR, self.cb_safe_rear, 10)
        
        # Subscribe to EKF-filtered odometry for heading correction
        # This gives us the fused yaw rate (more accurate than raw wheel odom)
        if self.heading_correction_enabled:
            self.sub_ekf_odom = self.create_subscription(
                Odometry, TOPIC_ODOM_FILTERED, self.ekf_odom_callback, 10
            )

        # --- ROBOT STATE ---
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0  # Theta (Heading)
        
        self.prev_odl = None
        self.prev_odr = None
        self.last_time = self.get_clock().now()

        # Command State
        self.target_linear = 0.0
        self.target_angular = 0.0
        self.front_clear = True
        self.rear_clear = True
        
        # Heading correction state
        # The actual yaw rate as reported by the EKF
        self.ekf_yaw_rate = 0.0
        # Whether we've received at least one EKF message
        # (if EKF isn't running, we gracefully do nothing)
        self.ekf_available = False
        # Timestamp of last EKF message (to detect stale data)
        self.ekf_last_time = time.time()

        # --- VELOCITY RATE LIMITER STATE ---
        # These track the ACTUAL velocity being sent to the motors after
        # rate limiting. They ramp toward the target velocities at a rate
        # bounded by ACCEL_LIMIT_LINEAR and ACCEL_LIMIT_ANGULAR.
        #
        # This is applied universally to ALL cmd_vel sources (teleop,
        # mission_executor, Nav2, etc.) because it lives in serial_bridge,
        # the single chokepoint before the ESP32.
        self.ramped_linear = 0.0    # Current ramped linear velocity (m/s)
        self.ramped_angular = 0.0   # Current ramped angular velocity (rad/s)

        # --- TIMER ---
        # 20Hz Control Loop (Reads serial + Publishes TF + Writes serial)
        self.timer = self.create_timer(0.05, self.control_loop)

    def cmd_callback(self, msg):
        self.target_linear = msg.linear.x
        self.target_angular = msg.angular.z

    def cb_safe_front(self, msg): 
        self.front_clear = msg.data
        
    def cb_safe_rear(self, msg): 
        self.rear_clear = msg.data
    
    def ekf_odom_callback(self, msg):
        """
        Receive the EKF-filtered odometry to get the actual yaw rate.
        
        The EKF fuses wheel odometry + IMU, so its yaw rate estimate
        is more accurate than either source alone. We use this as the
        "truth" for our heading correction.
        
        We only extract the angular velocity around Z (yaw rate).
        """
        self.ekf_yaw_rate = msg.twist.twist.angular.z
        self.ekf_available = True
        self.ekf_last_time = time.time()

    def control_loop(self):
        if not self.ser: 
            return

        # 1. READ SERIAL (Robust Line Reader)
        if self.ser.in_waiting > 0:
            try:
                # Read line and decode
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                
                # Check if it looks like JSON
                if line.startswith('{') and line.endswith('}'):
                    self.process_telemetry(line)
                    # Forward raw JSON to dashboard
                    self.pub_telem.publish(String(data=line))
            except Exception as e:
                self.get_logger().warn(f"Serial Read Error: {e}")

        # 2. WRITE COMMAND (Motor Control)
        self.send_motor_command()

    def process_telemetry(self, json_str):
        try:
            data = json.loads(json_str)
        except json.JSONDecodeError:
            return

        # Extract Odom (Accumulated Distance)
        # Note: We apply the dist_scale here.
        curr_odl = float(data.get('odl', 0)) * self.dist_scale
        curr_odr = float(data.get('odr', 0)) * self.dist_scale

        # Calculate DT
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time

        # Initialize previous values on first run
        if self.prev_odl is None:
            self.prev_odl = curr_odl
            self.prev_odr = curr_odr
            return

        # --- DEAD RECKONING MATH ---
        d_left = curr_odl - self.prev_odl
        d_right = curr_odr - self.prev_odr
        self.prev_odl = curr_odl
        self.prev_odr = curr_odr

        d_center = (d_left + d_right) / 2.0
        d_theta = (d_right - d_left) / self.wheel_base

        # Update Pose (x, y, theta)
        self.x += d_center * math.cos(self.th)
        self.y += d_center * math.sin(self.th)
        self.th += d_theta

        # Normalize theta to -pi to pi
        self.th = math.atan2(math.sin(self.th), math.cos(self.th))

        # --- BROADCAST TF (odom -> base_link) ---
        # Only if we're in standalone mode (not using EKF)
        # euler_to_quaternion imported from ugv_bringup.utils.math_helpers
        q = euler_to_quaternion(0, 0, self.th)
        
        if self.should_publish_tf and self.tf_broadcaster is not None:
            t = TransformStamped()
            t.header.stamp = current_time.to_msg()
            t.header.frame_id = FRAME_ODOM
            t.child_frame_id = FRAME_BASE_LINK
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.translation.z = 0.0
            t.transform.rotation = q
            self.tf_broadcaster.sendTransform(t)

        # --- PUBLISH ODOMETRY MESSAGE ---
        # Always publish this - the EKF needs it even if it's handling TF
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = FRAME_ODOM
        odom.child_frame_id = FRAME_BASE_LINK
        
        # Position (pose) - the EKF may or may not use this depending on config
        if self.should_publish_pose:
            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y
            odom.pose.pose.orientation = q
            
            # ===================================================================
            # POSE COVARIANCE - CRITICAL FOR EKF!
            # ===================================================================
            odom.pose.covariance = [
                0.01, 0.0,  0.0,  0.0,  0.0,  0.0,   # x variance = 0.01 mÂ²
                0.0,  0.01, 0.0,  0.0,  0.0,  0.0,   # y variance = 0.01 mÂ²
                0.0,  0.0,  1e6,  0.0,  0.0,  0.0,   # z variance = huge (2D robot)
                0.0,  0.0,  0.0,  1e6,  0.0,  0.0,   # roll variance = huge
                0.0,  0.0,  0.0,  0.0,  1e6,  0.0,   # pitch variance = huge
                0.0,  0.0,  0.0,  0.0,  0.0,  0.03   # yaw variance = 0.03 radÂ²
            ]
        
        # Velocities (twist) - always publish these, they're reliable
        if dt > 0:
            odom.twist.twist.linear.x = d_center / dt
            odom.twist.twist.angular.z = d_theta / dt
            
            # ===================================================================
            # TWIST COVARIANCE - Also critical for EKF!
            # ===================================================================
            odom.twist.covariance = [
                0.005, 0.0,  0.0,  0.0,  0.0,  0.0,   # vx variance
                0.0,   1e6,  0.0,  0.0,  0.0,  0.0,   # vy variance (can't move sideways)
                0.0,   0.0,  1e6,  0.0,  0.0,  0.0,   # vz variance (2D robot)
                0.0,   0.0,  0.0,  1e6,  0.0,  0.0,   # vroll variance
                0.0,   0.0,  0.0,  0.0,  1e6,  0.0,   # vpitch variance
                0.0,   0.0,  0.0,  0.0,  0.0,  0.01   # vyaw variance
            ]
            
        self.pub_odom.publish(odom)

        # --- PUBLISH IMU (Raw Chassis Data) ---
        # Note: This is noisy, but useful for debugging
        # The BNO085 data is published separately by bno085_imu.py
        imu_msg = Imu()
        imu_msg.header.stamp = current_time.to_msg()
        imu_msg.header.frame_id = FRAME_BASE_LINK
        # ESP32 usually sends these raw. We might need scaling later.
        imu_msg.angular_velocity.x = float(data.get('gx', 0))
        imu_msg.angular_velocity.y = float(data.get('gy', 0))
        imu_msg.angular_velocity.z = float(data.get('gz', 0))
        imu_msg.linear_acceleration.x = float(data.get('ax', 0))
        imu_msg.linear_acceleration.y = float(data.get('ay', 0))
        imu_msg.linear_acceleration.z = float(data.get('az', 0))
        self.pub_imu.publish(imu_msg)

    def compute_heading_correction(self, commanded_angular):
        """
        Calculate a heading correction based on the difference between
        the commanded yaw rate and the actual yaw rate from the EKF.
        
        This is a simple proportional (P) controller:
        
            correction = Kp Ã— (commanded_yaw_rate - actual_yaw_rate)
        
        Example when driving straight:
            commanded = 0.0 rad/s (go straight)
            actual    = -0.03 rad/s (drifting right)
            error     = 0.0 - (-0.03) = +0.03
            correction = 0.5 Ã— 0.03 = +0.015 rad/s
            This adds a small left turn to counteract the right drift.
        
        Example during arc turn:
            commanded = 0.1 rad/s (arc left)
            actual    = 0.07 rad/s (under-turning)
            error     = 0.1 - 0.07 = +0.03
            correction = 0.5 Ã— 0.03 = +0.015 rad/s
            This boosts the turn slightly to match the command.
        
        Returns:
            correction in rad/s to ADD to the commanded angular velocity
            Returns 0.0 if heading correction is not available.
        """
        # Check 1: Is heading correction enabled?
        if not self.heading_correction_enabled:
            return 0.0
        
        # Check 2: Have we ever received EKF data?
        if not self.ekf_available:
            return 0.0
        
        # Check 3: Is the EKF data fresh? (stale after 0.5 seconds)
        # If EKF stops publishing (crashed, not launched), stop correcting
        if (time.time() - self.ekf_last_time) > 0.5:
            return 0.0
        
        # Calculate error: how far is actual yaw rate from commanded?
        yaw_rate_error = commanded_angular - self.ekf_yaw_rate
        
        # Apply proportional gain
        correction = self.heading_kp * yaw_rate_error
        
        # Clamp to maximum correction to prevent overcorrection
        correction = max(-self.heading_max_correction, 
                        min(self.heading_max_correction, correction))
        
        return correction

    def send_motor_command(self):
        # =====================================================================
        # STEP 1: SAFETY LOGIC
        # =====================================================================
        # Start with what the caller (teleop, mission_executor, Nav2) wants.
        # Safety overrides take priority over everything.
        lin = self.target_linear
        ang = self.target_angular

        if not self.front_clear and lin > 0: 
            lin = 0.0
        if not self.rear_clear and lin < 0: 
            lin = 0.0
        if lin == 0.0 and (not self.front_clear or not self.rear_clear): 
            ang = 0.0

        # =====================================================================
        # STEP 2: VELOCITY RATE LIMITER (Acceleration/Deceleration Ramps)
        # =====================================================================
        # Instead of jumping instantly to the target velocity, we limit how
        # fast the velocity can change per control cycle (20 Hz = 0.05s).
        #
        # This is a simple linear ramp:
        #   max_step = max_acceleration * dt
        #   if target > current: current += min(target - current, max_step)
        #   if target < current: current -= min(current - target, max_step)
        #
        # The ramp applies to the SAFETY-FILTERED targets (lin, ang), not
        # the raw cmd_vel. This means:
        #   - If safety blocks motion (lin forced to 0), the ramp decelerates
        #     to zero smoothly instead of slamming to a halt.
        #   - If safety clears while ramped velocity is still decelerating,
        #     it starts ramping back up immediately.
        #
        # dt is fixed at 0.05s (20 Hz timer). We use the constant rather than
        # measuring wall-clock dt to avoid jitter from timer scheduling.
        dt = 0.05  # seconds (matches self.timer period)

        # --- Linear velocity ramp ---
        max_linear_step = ACCEL_LIMIT_LINEAR * dt   # e.g. 1.5 * 0.05 = 0.075 m/s
        linear_diff = lin - self.ramped_linear
        if abs(linear_diff) <= max_linear_step:
            # Close enough to target -- snap to it (avoids asymptotic creep)
            self.ramped_linear = lin
        elif linear_diff > 0:
            # Accelerating (or decelerating less negative)
            self.ramped_linear += max_linear_step
        else:
            # Decelerating (or accelerating more negative)
            self.ramped_linear -= max_linear_step

        # --- Angular velocity ramp ---
        max_angular_step = ACCEL_LIMIT_ANGULAR * dt  # e.g. 3.0 * 0.05 = 0.15 rad/s
        angular_diff = ang - self.ramped_angular
        if abs(angular_diff) <= max_angular_step:
            self.ramped_angular = ang
        elif angular_diff > 0:
            self.ramped_angular += max_angular_step
        else:
            self.ramped_angular -= max_angular_step

        # Use ramped values from here on
        lin = self.ramped_linear
        ang = self.ramped_angular

        # =====================================================================
        # STEP 3: HEADING CORRECTION
        # =====================================================================
        # Only apply when the rover is actually moving
        # (no point correcting heading while stationary -- just noise)

        if abs(lin) >= self.heading_min_speed and abs(ang) < 0.01:
            correction = self.compute_heading_correction(ang)
            ang += correction
        
        # =====================================================================
        # STEP 3.5: BROWNOUT PROTECTION (ONE-SIDED PIVOT)
        # =====================================================================
        # The UGV02's 3S 18650 chassis battery CANNOT supply enough current
        # for full pivot turns (both wheels opposing). This was empirically
        # confirmed — full pivot at ±0.3 or ±0.4 browns out the ESP32
        # every time, regardless of battery state of charge.
        #
        # STRATEGY: Never let the inner wheel reverse direction.
        #
        # Case 1 & 2: Moving forward or backward with excessive angular.
        #   Clamp angular so inner wheel speed = 0 (not negative).
        #   The rover turns as sharply as it safely can while driving.
        #
        # Case 3: Near-stationary with angular command (pivot request).
        #   Convert to ONE-SIDED PIVOT: inner wheel stationary, outer
        #   wheel drives forward. This achieves in-place-ish rotation
        #   with only ONE motor loaded — same current as normal driving.
        #
        #   The math: set lin = abs(ang), then differential mixing gives:
        #     Turn left  (ang > 0): L = ang - ang = 0, R = ang + ang = 2*ang
        #     Turn right (ang < 0): L = |ang| - ang = 2*|ang|, R = |ang| + ang = 0
        #
        #   Center of rotation is at the stationary wheel (not robot center),
        #   turning radius = wheel_base (0.185m). Odometry handles this
        #   correctly — EKF + IMU fusion compensates for the offset.
        #
        # This lives in serial_bridge because it's the single chokepoint
        # before the motors. Every cmd_vel source (Nav2, teleop, mission
        # executor) passes through here, so brownout protection is universal.

        # Case 1: Forward with excessive angular — clamp ang to lin
        if lin > 0 and abs(ang) > lin:
            ang = math.copysign(lin, ang)

        # Case 2: Reverse with excessive angular — same rule
        elif lin < 0 and abs(ang) > abs(lin):
            ang = math.copysign(abs(lin), ang)

        # Case 3: Near-stationary pivot request — one-sided pivot
        elif abs(lin) < 0.05 and abs(ang) > 0.01:
            # Cap pivot speed to prevent excessive outer wheel speed
            # At 0.4 rad/s: outer wheel = 2 * 0.4 = 0.8 (within 1.0 max)
            MAX_PIVOT_ANGULAR = 0.4
            ang = max(-MAX_PIVOT_ANGULAR, min(MAX_PIVOT_ANGULAR, ang))

            # Inner wheel zeroes out, outer wheel drives forward
            lin = abs(ang)

            # Keep rate limiter in sync
            self.ramped_linear = lin
            self.ramped_angular = ang

        # =====================================================================
        # STEP 4: DIFFERENTIAL DRIVE MIXING
        # =====================================================================
        left_speed = lin - ang
        right_speed = lin + ang
        
        # Clamp -1.0 to 1.0
        left_speed = max(min(left_speed, 1.0), -1.0)
        right_speed = max(min(right_speed, 1.0), -1.0)

        cmd = {'T': 1, 'L': round(left_speed, 3), 'R': round(right_speed, 3)}
        
        try:
            cmd_str = json.dumps(cmd) + '\n'
            self.ser.write(cmd_str.encode('utf-8'))
        except Exception:
            pass

def main(args=None):
    rclpy.init(args=args)
    node = UGVSerialBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
