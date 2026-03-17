#!/usr/bin/env python3
"""
bno085_imu.py - BNO085 IMU Driver for ROS 2 (Hardened, EKF-Ready)

CRITICAL FIX (February 2026):
=============================
The BNO085 quaternion represents orientation in the SENSOR's coordinate frame.
If the sensor is mounted with Y-forward (as on UGV02), we must rotate the
quaternion by -90° around Z to align with ROS convention (X-forward).

Previously, only the vectors (gyro, accel) were rotated, but the quaternion
was passed through unchanged. This caused a 90° yaw offset in EKF output.

HARDENING (February 2026):
==========================
The BNO085's I2C implementation violates the I2C protocol specification,
causing intermittent [Errno 121] Remote I/O errors — especially under
motor EMI or at higher bus speeds. When the IMU goes silent, the EKF
freezes its heading estimate and the heading correction controller in
serial_bridge.py drives the rover in circles.

This version adds:
  1. RETRY with backoff: Transient I2C errors are retried up to
     MAX_CONSECUTIVE_ERRORS times before declaring a failure.
  2. FULL RE-INITIALIZATION: After too many consecutive errors, the
     entire I2C bus and BNO085 are torn down and rebuilt from scratch.
     This recovers from BNO085 internal resets (which lose the
     enabled feature reports).
  3. STALENESS TOPIC: Publishes a Bool on /imu/healthy so that other
     nodes (serial_bridge heading correction, mission executor) can
     detect when IMU data is stale and disable heading-dependent
     control loops, instead of blindly trusting frozen data.
  4. GRACEFUL DEGRADATION: The node never crashes on I2C errors.
     It logs, retries, re-inits, and keeps trying indefinitely.
     The rover can still operate on wheel odometry alone while
     the IMU recovers.

COORDINATE SYSTEMS:
- BNO085 sensor: Y-forward, X-right, Z-up
- ROS REP-103:   X-forward, Y-left, Z-up
- Required rotation: -90° (or +270°) around Z axis

Author: Daniel Nugroho
Date: February 2026
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, MagneticField
from std_msgs.msg import Header, Bool

import time
import math
import board
import busio

# =============================================================================
# SHARED IMPORTS (Phase 1 refactor)
# =============================================================================
# quaternion_multiply was previously a class method (27 lines).
# Now imported from shared math_helpers to eliminate duplication.
# Topic constants prevent typo-induced silent failures.
from ugv_bringup.utils.math_helpers import quaternion_multiply
from ugv_bringup.utils.constants import (
    TOPIC_IMU,                  # '/imu/data'
    FRAME_IMU,                  # 'imu_link'
)

# =============================================================================
# BNO085 LIBRARY IMPORTS
# =============================================================================
try:
    from adafruit_bno08x.i2c import BNO08X_I2C
    from adafruit_bno08x import (
        BNO_REPORT_ROTATION_VECTOR,
        BNO_REPORT_GYROSCOPE,
        BNO_REPORT_ACCELEROMETER,
        BNO_REPORT_MAGNETOMETER,
    )
    BNO085_AVAILABLE = True
except ImportError:
    BNO085_AVAILABLE = False


# =============================================================================
# HARDENING CONSTANTS
# =============================================================================
# These control how aggressively the driver retries and re-initializes.
# Tuned for the UGV02's I2C environment (100kHz, shared bus with INA219,
# motor EMI present during driving).

# How many consecutive read errors before attempting full re-initialization.
# At 50Hz, 10 errors = 0.2 seconds of lost data. The EKF can coast on
# wheel odometry alone for a few seconds, so this is acceptable.
MAX_CONSECUTIVE_ERRORS = 10

# How many full re-initializations to attempt before giving up and going
# into a slow retry mode. Each re-init takes ~1-2 seconds.
MAX_REINIT_ATTEMPTS = 3

# After exhausting all re-init attempts, wait this long before trying
# again. This prevents hammering a broken I2C bus indefinitely.
# The node stays alive and keeps publishing /imu/healthy = False.
REINIT_COOLDOWN_SEC = 10.0

# Brief pause between consecutive I2C read retries (seconds).
# Gives the BNO085's internal processor time to recover from whatever
# caused the NACK. Too short = same error repeated. Too long = data gap.
RETRY_DELAY_SEC = 0.05


class BNO085ImuNode(Node):
    """
    ROS 2 Node that interfaces with the BNO085 IMU.

    Publishes:
        /imu/data       (sensor_msgs/Imu)          - orientation, gyro, accel
        /imu/mag        (sensor_msgs/MagneticField) - magnetometer
        /imu/healthy    (std_msgs/Bool)             - True when data is flowing

    The /imu/healthy topic allows other nodes to detect IMU failure and
    gracefully disable heading-dependent control (e.g., heading correction
    in serial_bridge.py).
    """

    def __init__(self):
        super().__init__('bno085_imu')

        # =====================================================================
        # PARAMETERS
        # =====================================================================
        self.declare_parameter('i2c_address', 0x4A)
        self.declare_parameter('i2c_frequency', 100000)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('frame_id', FRAME_IMU)  # Was hardcoded 'imu_link'
        self.declare_parameter('publish_mag', True)

        # Covariance parameters
        self.declare_parameter('orientation_variance', 0.003)
        self.declare_parameter('angular_velocity_variance', 0.0004)
        self.declare_parameter('linear_acceleration_variance', 0.01)

        # Get parameter values
        self.i2c_address = self.get_parameter('i2c_address').value
        self.i2c_frequency = self.get_parameter('i2c_frequency').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.frame_id = self.get_parameter('frame_id').value
        self.publish_mag = self.get_parameter('publish_mag').value

        self.orientation_var = self.get_parameter('orientation_variance').value
        self.angular_vel_var = self.get_parameter('angular_velocity_variance').value
        self.linear_accel_var = self.get_parameter('linear_acceleration_variance').value

        # =====================================================================
        # PRE-COMPUTE ROTATION QUATERNION
        # =====================================================================
        # To rotate from BNO085 frame (Y-forward) to ROS frame (X-forward),
        # we need to rotate -90° around Z axis.
        #
        # Quaternion for -90° rotation around Z:
        #   q = [0, 0, sin(-45°), cos(-45°)]
        #   q = [0, 0, -0.7071, 0.7071]
        #
        # This will be used to transform the BNO085 quaternion to ROS frame.
        # =====================================================================
        angle = -math.pi / 2  # -90 degrees
        self.rot_quat = (0.0, 0.0, math.sin(angle / 2), math.cos(angle / 2))
        # rot_quat = (0, 0, -0.7071067811865476, 0.7071067811865476)

        self.get_logger().info(
            f'Mounting rotation quaternion (Z -90°): {self.rot_quat}'
        )

        # =====================================================================
        # CHECK LIBRARY AVAILABILITY
        # =====================================================================
        if not BNO085_AVAILABLE:
            self.get_logger().fatal(
                'adafruit-circuitpython-bno08x not installed!'
            )
            raise RuntimeError('BNO085 library not available')

        # =====================================================================
        # PUBLISHERS
        # =====================================================================
        self.imu_pub = self.create_publisher(Imu, TOPIC_IMU, 10)

        if self.publish_mag:
            self.mag_pub = self.create_publisher(MagneticField, '/imu/mag', 10)

        # Health status topic: other nodes subscribe to know if IMU is alive.
        # Published at the same rate as IMU data (every timer tick).
        self.health_pub = self.create_publisher(Bool, '/imu/healthy', 10)

        # =====================================================================
        # HARDENING STATE
        # =====================================================================
        # Track consecutive errors to decide when to retry vs re-initialize.
        self.consecutive_errors = 0

        # Track re-initialization attempts to avoid infinite loops.
        self.reinit_attempts = 0

        # Timestamp of last successful re-initialization attempt.
        # Used to enforce the cooldown period between re-init cycles.
        self.last_reinit_time = 0.0

        # Whether the sensor is currently operational and producing data.
        # Starts False until first successful read.
        self.sensor_healthy = False

        # Whether we're in cooldown mode (waiting before next re-init cycle).
        self.in_cooldown = False

        # =====================================================================
        # INITIALIZE I2C AND BNO085
        # =====================================================================
        # These are set by _init_sensor(). Kept as instance variables so
        # _reinit_sensor() can tear them down and rebuild.
        self.i2c = None
        self.bno = None

        if not self._init_sensor():
            # Initial setup failed. The timer will keep trying via
            # re-initialization logic. Node does NOT crash.
            self.get_logger().error(
                'Initial BNO085 setup failed — will retry in background'
            )

        # =====================================================================
        # CREATE TIMER
        # =====================================================================
        timer_period = 1.0 / self.publish_rate
        self.timer = self.create_timer(timer_period, self.read_and_publish)

        self.get_logger().info(
            f'Publishing IMU data at {self.publish_rate}Hz on {TOPIC_IMU}'
        )
        self.get_logger().info(
            f'Health status on /imu/healthy '
            f'(error threshold: {MAX_CONSECUTIVE_ERRORS}, '
            f'max re-inits: {MAX_REINIT_ATTEMPTS}, '
            f'cooldown: {REINIT_COOLDOWN_SEC}s)'
        )

    # =========================================================================
    # SENSOR INITIALIZATION (used for both first start and recovery)
    # =========================================================================

    def _init_sensor(self) -> bool:
        """
        Initialize the I2C bus and BNO085 sensor.

        Returns True on success, False on failure.
        Does NOT raise exceptions — all errors are caught and logged.

        This method is called:
          1. Once during __init__() for first startup.
          2. By _reinit_sensor() after tearing down a failed connection.
        """
        self.get_logger().info(
            f'Initializing BNO085 at I2C address 0x{self.i2c_address:02X}'
        )

        try:
            # Create a fresh I2C bus instance.
            # IMPORTANT: The 'frequency' parameter is IGNORED by the Pi 5
            # kernel driver. The actual I2C bus speed is set in:
            #   /boot/firmware/config.txt → dtparam=i2c_arm_baudrate=100000
            # We pass it here only so the code documents what speed the
            # system is configured to use. If you change the bus speed,
            # update BOTH config.txt AND this default parameter.
            self.i2c = busio.I2C(board.SCL, board.SDA,
                                 frequency=self.i2c_frequency)

            # Create the BNO085 driver instance. This performs the SHTP
            # handshake and reads the sensor's product ID.
            self.bno = BNO08X_I2C(self.i2c, address=self.i2c_address)

            # Brief pause for the sensor's internal processor to stabilize
            # after the SHTP handshake.
            time.sleep(0.1)

            # Enable the sensor reports we need. Each enable_feature() call
            # sends an SHTP command to the BNO085's ARM Cortex-M0 processor.
            # If the sensor resets (power glitch, I2C error), these features
            # are lost and must be re-enabled — that's what _reinit_sensor()
            # handles.
            self.bno.enable_feature(BNO_REPORT_ROTATION_VECTOR)
            self.bno.enable_feature(BNO_REPORT_GYROSCOPE)
            self.bno.enable_feature(BNO_REPORT_ACCELEROMETER)

            if self.publish_mag:
                self.bno.enable_feature(BNO_REPORT_MAGNETOMETER)

            self.get_logger().info('BNO085 initialized successfully!')
            self.sensor_healthy = True
            self.consecutive_errors = 0
            return True

        except Exception as e:
            self.get_logger().error(f'Failed to initialize BNO085: {e}')
            self.sensor_healthy = False
            # Clean up partial initialization so _reinit_sensor() starts fresh
            self._cleanup_sensor()
            return False

    def _cleanup_sensor(self):
        """
        Tear down the I2C bus and BNO085 driver instance.

        Called before re-initialization to ensure a clean state. The Adafruit
        busio.I2C object holds a file descriptor to /dev/i2c-1; if we don't
        close it, the next I2C() call may fail or leak resources.
        """
        # Release the BNO085 driver first (it holds a reference to i2c)
        self.bno = None

        # Close and release the I2C bus
        if self.i2c is not None:
            try:
                # busio.I2C has a deinit() method that releases the
                # underlying file descriptor.
                self.i2c.deinit()
            except Exception:
                pass  # Already closed or never fully opened
            self.i2c = None

    def _reinit_sensor(self) -> bool:
        """
        Full tear-down and re-initialization of the I2C bus and BNO085.

        This is the nuclear option — used when consecutive read errors exceed
        the threshold, indicating the BNO085 has likely reset internally
        (losing its enabled feature reports) or the I2C bus is in a bad state.

        Returns True on success, False on failure.

        Recovery strategy:
          1. Close existing I2C connection (release /dev/i2c-1 file descriptor)
          2. Wait briefly for the I2C bus to settle
          3. Open a fresh I2C connection
          4. Re-initialize the BNO085 (SHTP handshake + enable features)

        If this fails, the caller increments reinit_attempts and may enter
        cooldown mode.
        """
        self.get_logger().warn(
            f'Attempting full BNO085 re-initialization '
            f'(attempt {self.reinit_attempts + 1}/{MAX_REINIT_ATTEMPTS})'
        )

        # Step 1: Tear down everything
        self._cleanup_sensor()

        # Step 2: Wait for I2C bus and BNO085 to settle.
        # The BNO085 datasheet specifies ~100ms for reset recovery.
        # We use 500ms for extra margin — EMI-induced resets may leave
        # the internal state machine in a weird place that needs more time.
        time.sleep(0.5)

        # Step 3: Fresh initialization
        self.last_reinit_time = time.time()
        return self._init_sensor()

    # =========================================================================
    # MAIN PUBLISH LOOP (called by timer at publish_rate Hz)
    # =========================================================================

    def read_and_publish(self):
        """
        Read all sensor data from BNO085 and publish to ROS topics.

        HARDENING LOGIC:
        ================
        This method implements a three-tier recovery strategy:

        Tier 1 — RETRY: On a read error, increment the error counter and
                 return. The next timer tick will try again. Brief I2C
                 glitches (single NACK from motor EMI) recover here.

        Tier 2 — RE-INIT: After MAX_CONSECUTIVE_ERRORS consecutive failures,
                 perform a full tear-down and re-initialization. This recovers
                 from BNO085 internal resets where the sensor is alive but has
                 lost its enabled feature reports.

        Tier 3 — COOLDOWN: After MAX_REINIT_ATTEMPTS failed re-inits, enter
                 cooldown mode. The node stays alive, publishes healthy=False,
                 and retries re-initialization every REINIT_COOLDOWN_SEC seconds.
                 This prevents hammering a physically broken I2C bus.

        Throughout all tiers, the /imu/healthy topic reflects the current state
        so other nodes can adapt their behavior.
        """

        # ---------------------------------------------------------------------
        # ALWAYS publish health status, even when sensor is down.
        # This is the most important output for system resilience.
        # Other nodes (serial_bridge heading correction, mission executor)
        # should subscribe to this and disable heading-dependent control
        # when healthy=False.
        # ---------------------------------------------------------------------
        health_msg = Bool()
        health_msg.data = self.sensor_healthy
        self.health_pub.publish(health_msg)

        # ---------------------------------------------------------------------
        # COOLDOWN CHECK: If we've exhausted re-init attempts, wait before
        # trying again. During cooldown the node is alive but not reading
        # the sensor — it just publishes healthy=False each tick.
        # ---------------------------------------------------------------------
        if self.in_cooldown:
            elapsed = time.time() - self.last_reinit_time
            if elapsed < REINIT_COOLDOWN_SEC:
                # Still in cooldown, nothing to do
                return

            # Cooldown expired — reset counters and try a fresh re-init cycle
            self.get_logger().info(
                f'Cooldown expired ({REINIT_COOLDOWN_SEC}s). '
                f'Retrying BNO085 initialization...'
            )
            self.in_cooldown = False
            self.reinit_attempts = 0
            # Fall through to the re-init check below (sensor is not healthy)

        # ---------------------------------------------------------------------
        # RE-INITIALIZATION CHECK: If sensor is down (either from startup
        # failure or accumulated errors), attempt re-init.
        # ---------------------------------------------------------------------
        if self.bno is None:
            # Sensor is not initialized. Try to bring it up.
            if self.reinit_attempts >= MAX_REINIT_ATTEMPTS:
                # Too many failed re-inits. Enter cooldown.
                if not self.in_cooldown:
                    self.get_logger().error(
                        f'BNO085 re-initialization failed {MAX_REINIT_ATTEMPTS} '
                        f'times. Entering cooldown for {REINIT_COOLDOWN_SEC}s. '
                        f'Check I2C wiring and run: i2cdetect -y 1'
                    )
                    self.in_cooldown = True
                    self.last_reinit_time = time.time()
                return

            if self._reinit_sensor():
                # Success! Reset error tracking.
                self.reinit_attempts = 0
                self.consecutive_errors = 0
                self.get_logger().info(
                    'BNO085 re-initialization successful. Resuming data.'
                )
            else:
                # Failed. Increment attempt counter.
                self.reinit_attempts += 1
                self.get_logger().warn(
                    f'BNO085 re-initialization failed '
                    f'({self.reinit_attempts}/{MAX_REINIT_ATTEMPTS})'
                )
            return  # Either way, skip this read cycle to let things settle

        # ---------------------------------------------------------------------
        # NORMAL READ: Sensor is initialized, attempt to read data.
        # ---------------------------------------------------------------------
        stamp = self.get_clock().now().to_msg()

        # =================================================================
        # READ SENSOR DATA (with error handling)
        # =================================================================
        try:
            # BNO085 quaternion: (i, j, k, real) = (x, y, z, w)
            quat = self.bno.quaternion
            gyro = self.bno.gyro
            accel = self.bno.acceleration

            if self.publish_mag:
                mag = self.bno.magnetic
            else:
                mag = None

        except Exception as e:
            # ---------------------------------------------------------
            # TIER 1: RETRY LOGIC
            #
            # Increment error counter and return. Most I2C glitches are
            # single-NACK events caused by motor EMI — the next read
            # (20ms later at 50Hz) usually succeeds.
            #
            # We only log every Nth error to avoid flooding the console,
            # which itself can cause performance issues on the Pi 5.
            # ---------------------------------------------------------
            self.consecutive_errors += 1
            self.sensor_healthy = False

            # Log first error, then every 10th, and when threshold is hit
            if (self.consecutive_errors == 1 or
                    self.consecutive_errors % 10 == 0 or
                    self.consecutive_errors == MAX_CONSECUTIVE_ERRORS):
                self.get_logger().warn(
                    f'I2C read error ({self.consecutive_errors}/'
                    f'{MAX_CONSECUTIVE_ERRORS}): {e}'
                )

            # ---------------------------------------------------------
            # TIER 2: RE-INITIALIZATION TRIGGER
            #
            # Too many consecutive errors means the sensor has likely
            # reset internally (lost feature reports) or the I2C bus
            # is stuck. Tear down and rebuild.
            # ---------------------------------------------------------
            if self.consecutive_errors >= MAX_CONSECUTIVE_ERRORS:
                self.get_logger().warn(
                    f'{MAX_CONSECUTIVE_ERRORS} consecutive I2C errors. '
                    f'Triggering full BNO085 re-initialization.'
                )
                self._cleanup_sensor()
                # bno is now None, next tick will enter re-init path above

            # Brief pause before next retry (if not re-initializing).
            # This prevents hammering the I2C bus with rapid retries
            # when the sensor is struggling.
            elif self.consecutive_errors > 1:
                time.sleep(RETRY_DELAY_SEC)

            return

        # =================================================================
        # SUCCESSFUL READ — reset error tracking
        # =================================================================
        if self.consecutive_errors > 0:
            # We recovered from errors without needing re-initialization.
            # Log it so the operator knows the system self-healed.
            if self.consecutive_errors >= 3:
                self.get_logger().info(
                    f'BNO085 recovered after {self.consecutive_errors} '
                    f'consecutive I2C errors.'
                )
            self.consecutive_errors = 0

        self.sensor_healthy = True

        # =================================================================
        # COORDINATE TRANSFORMATION
        # =================================================================
        # The BNO085 is mounted with Y-forward on the robot.
        # ROS expects X-forward (REP-103).
        # We need to rotate everything by -90° around Z.
        #
        # For VECTORS (gyro, accel):
        #   ROS_x =  BNO_y
        #   ROS_y = -BNO_x
        #   ROS_z =  BNO_z
        #
        # For QUATERNION:
        #   q_ros = q_rotation * q_bno
        #   where q_rotation is -90° around Z
        # =================================================================

        if quat is not None and gyro is not None and accel is not None:
            imu_msg = Imu()

            # Header
            imu_msg.header = Header()
            imu_msg.header.stamp = stamp
            imu_msg.header.frame_id = self.frame_id

            # ---------------------------------------------------------
            # ROTATE VECTORS (same as before)
            # ---------------------------------------------------------
            # Acceleration: Y-forward to X-forward
            accel_ros_x = accel[1]       # BNO Y → ROS X
            accel_ros_y = -accel[0]      # BNO X → ROS -Y
            accel_ros_z = accel[2]       # Z unchanged

            # Angular velocity: Y-forward to X-forward
            gyro_ros_x = gyro[1]         # BNO Y → ROS X
            gyro_ros_y = -gyro[0]        # BNO X → ROS -Y
            gyro_ros_z = gyro[2]         # Z unchanged

            # ---------------------------------------------------------
            # ROTATE QUATERNION (THIS IS THE FIX!)
            # ---------------------------------------------------------
            # The BNO085 quaternion is in the sensor's frame (Y-forward).
            # We must rotate it to ROS frame (X-forward).
            #
            # q_ros = q_mounting_rotation * q_sensor
            #
            # Note: quaternion multiplication is NOT commutative!
            # The order matters. q1 * q2 applies q1 first, then q2.
            # We want to apply the mounting rotation TO the sensor reading.
            # ---------------------------------------------------------

            # BNO085 returns (i, j, k, real) = (x, y, z, w)
            q_sensor = (quat[0], quat[1], quat[2], quat[3])

            # Apply mounting rotation: rotate sensor frame to ROS frame
            # quaternion_multiply imported from ugv_bringup.utils.math_helpers
            q_ros = quaternion_multiply(self.rot_quat, q_sensor)

            # Normalize the quaternion (important for numerical stability)
            q_norm = math.sqrt(
                q_ros[0]**2 + q_ros[1]**2 + q_ros[2]**2 + q_ros[3]**2
            )
            if q_norm > 0:
                q_ros = (
                    q_ros[0] / q_norm, q_ros[1] / q_norm,
                    q_ros[2] / q_norm, q_ros[3] / q_norm,
                )

            # ---------------------------------------------------------
            # SET MESSAGE VALUES
            # ---------------------------------------------------------

            # Orientation (rotated quaternion)
            imu_msg.orientation.x = q_ros[0]
            imu_msg.orientation.y = q_ros[1]
            imu_msg.orientation.z = q_ros[2]
            imu_msg.orientation.w = q_ros[3]

            # Angular velocity (rotated)
            imu_msg.angular_velocity.x = gyro_ros_x
            imu_msg.angular_velocity.y = gyro_ros_y
            imu_msg.angular_velocity.z = gyro_ros_z

            # Linear acceleration (rotated)
            imu_msg.linear_acceleration.x = accel_ros_x
            imu_msg.linear_acceleration.y = accel_ros_y
            imu_msg.linear_acceleration.z = accel_ros_z

            # ---------------------------------------------------------
            # COVARIANCE MATRICES
            # ---------------------------------------------------------
            imu_msg.orientation_covariance = [
                self.orientation_var, 0.0, 0.0,
                0.0, self.orientation_var, 0.0,
                0.0, 0.0, self.orientation_var
            ]

            imu_msg.angular_velocity_covariance = [
                self.angular_vel_var, 0.0, 0.0,
                0.0, self.angular_vel_var, 0.0,
                0.0, 0.0, self.angular_vel_var
            ]

            imu_msg.linear_acceleration_covariance = [
                self.linear_accel_var, 0.0, 0.0,
                0.0, self.linear_accel_var, 0.0,
                0.0, 0.0, self.linear_accel_var
            ]

            self.imu_pub.publish(imu_msg)

        # =================================================================
        # PUBLISH MAGNETOMETER
        # =================================================================
        if self.publish_mag and mag is not None:
            mag_msg = MagneticField()

            mag_msg.header = Header()
            mag_msg.header.stamp = stamp
            mag_msg.header.frame_id = self.frame_id

            # Rotate magnetometer vector same as others
            # BNO085 returns µT, ROS expects Tesla
            mag_msg.magnetic_field.x = mag[1] * 1e-6   # BNO Y → ROS X
            mag_msg.magnetic_field.y = -mag[0] * 1e-6  # BNO X → ROS -Y
            mag_msg.magnetic_field.z = mag[2] * 1e-6   # Z unchanged

            mag_variance = 4e-12
            mag_msg.magnetic_field_covariance = [
                mag_variance, 0.0, 0.0,
                0.0, mag_variance, 0.0,
                0.0, 0.0, mag_variance
            ]

            self.mag_pub.publish(mag_msg)


def main(args=None):
    rclpy.init(args=args)

    try:
        node = BNO085ImuNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f'BNO085 IMU node error: {e}')
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
