#!/usr/bin/env python3
"""
virtual_bumper.py - Ultrasonic obstacle detection for UGV02

Uses two RCWL-1601 ultrasonic sensors mounted on the front-left and front-right
of the rover to detect obstacles and publish safety flags.

PHYSICAL WIRING (as of February 2026):
=======================================
  Front Left Sensor:
    VCC     -> Pin 1  (3.3V)
    GND     -> Pin 9  (GND)
    Trigger -> GPIO26 (Pin 37)
    Echo    -> GPIO19 (Pin 35)

  Front Right Sensor:
    VCC     -> Pin 17 (3.3V)
    GND     -> Pin 25 (GND)
    Trigger -> GPIO6  (Pin 31)
    Echo    -> GPIO13 (Pin 33)

  NOTE: The Raspberry Pi 5 pin assignment document lists different pins
  (GPIO17/27/16/20) â€” that document is OUTDATED. The values above match
  the actual physical wiring.

GPIO CONFLICT PREVENTION (7 February 2026):
==========================================
The BNO085 IMU uses Adafruit Blinka which initializes its own GPIO layer
via `import board`. On Raspberry Pi 5, this contaminates the GPIO subsystem
and breaks gpiozero's access to pins â€” even pins Blinka doesn't use.

SYMPTOMS of this conflict:
  - Both sensors stuck at max_distance (2.0m)
  - Sensors work fine when IMU node is NOT running
  - Sensors work fine when virtual_bumper starts BEFORE the IMU

SOLUTION (two-part fix):
  1. Explicitly set gpiozero's pin factory to LGPIOFactory BEFORE
     importing DistanceSensor. This ensures consistent GPIO access.
  2. In the launch file, virtual_bumper starts FIRST, then the IMU
     node starts 3 seconds later via TimerAction. This gives gpiozero
     time to claim the GPIO pins before Blinka can interfere.

If sensors are STILL stuck at 2.0m after both fixes:
  - Check physical wiring (loose jumper wires are the #1 cause)
  - Try increasing the TimerAction delay from 3s to 5s in the launch file
  - Last resort: install pigpiod on the host for a more robust GPIO backend

ROS 2 TOPICS PUBLISHED:
========================
  safety/front_clear  (Bool)   - True if both front sensors see no obstacle
  safety/rear_clear   (Bool)   - True (always, no rear sensors yet)
  safety/dist_left    (Float32) - Left sensor distance in meters
  safety/dist_right   (Float32) - Right sensor distance in meters

ROS 2 PARAMETERS:
==================
  stop_distance (float, default 0.30) - Stop if obstacle closer than this (m)
  max_range     (float, default 4.00) - Hardware cap for echo timeout (m)
  publish_rate  (float, default 10.0) - How often to read sensors (Hz)

NOTE ON max_range:
  The RCWL-1601 datasheet claims ~4m maximum range, but accuracy degrades
  significantly beyond ~1m. That's fine — we only care about the 0.30m
  stop distance for safety. The max_range parameter controls how long
  gpiozero waits for the echo pulse before giving up. Setting it higher
  (4m) means readings beyond 2m now show actual varying distances instead
  of being capped at a fixed ceiling. This makes stuck-sensor detection
  much more reliable: a working sensor in open space shows noisy readings
  around 3-4m, while a broken sensor reads exactly max_range every time.

Author: Daniel Nugroho
Date: February 2026
"""

# =============================================================================
# CRITICAL: Set pin factory BEFORE importing DistanceSensor
# =============================================================================
# This MUST happen before any gpiozero device class is imported.
# If you move the DistanceSensor import above this block, the fix breaks.
# =============================================================================
from gpiozero.pins.lgpio import LGPIOFactory
from gpiozero import Device

# Force gpiozero to use the lgpio backend explicitly.
# Without this, gpiozero auto-detects a backend which can conflict with
# Adafruit Blinka's GPIO initialization (used by the BNO085 IMU node).
Device.pin_factory = LGPIOFactory()

# NOW it's safe to import DistanceSensor
from gpiozero import DistanceSensor

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32


# =============================================================================
# DEFAULT PIN MAPPING (BCM Mode)
# =============================================================================
# These match the CURRENT physical wiring on the rover.
# If you rewire, update these values AND the docstring above.
# =============================================================================
DEFAULT_TRIG_L = 26   # Front Left Trigger  -> GPIO26 (Pin 37)
DEFAULT_ECHO_L = 19   # Front Left Echo     -> GPIO19 (Pin 35)
DEFAULT_TRIG_R = 6    # Front Right Trigger -> GPIO6  (Pin 31)
DEFAULT_ECHO_R = 13   # Front Right Echo    -> GPIO13 (Pin 33)


class VirtualBumper(Node):
    """
    ROS 2 node that reads two front-facing ultrasonic sensors and publishes
    safety flags + distance readings for the dashboard and teleop nodes.
    """

    def __init__(self):
        super().__init__('virtual_bumper')

        # =====================================================================
        # DECLARE ROS PARAMETERS
        # =====================================================================
        # These can be overridden from the launch file without editing code.
        # Example in launch file:
        #   parameters=[{'stop_distance': 0.25, 'publish_rate': 15.0}]
        # =====================================================================
        self.declare_parameter('stop_distance', 0.30)   # meters
        self.declare_parameter('max_range', 4.0)          # meters (RCWL-1601 hw limit)
        self.declare_parameter('publish_rate', 10.0)      # Hz

        # Read parameter values
        self.stop_distance = self.get_parameter('stop_distance').value
        self.max_range = self.get_parameter('max_range').value
        self.publish_rate = self.get_parameter('publish_rate').value

        # =====================================================================
        # PUBLISHERS
        # =====================================================================
        # Safety flags â€” consumed by wasd_teleop.py to block forward motion
        self.pub_front_safe = self.create_publisher(Bool, 'safety/front_clear', 10)
        self.pub_rear_safe = self.create_publisher(Bool, 'safety/rear_clear', 10)

        # Raw distances â€” consumed by ugv_dashboard.py for display
        self.pub_dist_l = self.create_publisher(Float32, 'safety/dist_left', 10)
        self.pub_dist_r = self.create_publisher(Float32, 'safety/dist_right', 10)

        # =====================================================================
        # INITIALIZE ULTRASONIC SENSORS
        # =====================================================================
        # Track whether each sensor initialized successfully.
        # If a sensor fails to init (bad wiring, GPIO conflict), we log an
        # error but keep running â€” LiDAR is the primary safety system,
        # ultrasonics are a backup layer.
        # =====================================================================
        self.sensor_left = None
        self.sensor_right = None

        try:
            self.sensor_left = DistanceSensor(
                echo=DEFAULT_ECHO_L,
                trigger=DEFAULT_TRIG_L,
                max_distance=self.max_range,
                queue_len=3  # average over 3 readings for noise reduction
            )
            self.get_logger().info(
                f"Left sensor OK: Trig=GPIO{DEFAULT_TRIG_L}, Echo=GPIO{DEFAULT_ECHO_L}"
            )
        except Exception as e:
            self.get_logger().error(f"Left sensor FAILED to initialize: {e}")

        try:
            self.sensor_right = DistanceSensor(
                echo=DEFAULT_ECHO_R,
                trigger=DEFAULT_TRIG_R,
                max_distance=self.max_range,
                queue_len=3
            )
            self.get_logger().info(
                f"Right sensor OK: Trig=GPIO{DEFAULT_TRIG_R}, Echo=GPIO{DEFAULT_ECHO_R}"
            )
        except Exception as e:
            self.get_logger().error(f"Right sensor FAILED to initialize: {e}")

        # =====================================================================
        # STUCK READING DETECTION
        # =====================================================================
        # If a sensor returns max_range for many consecutive readings,
        # it's likely stuck due to GPIO conflict or disconnected wiring.
        #
        # With max_range at 4m, a working sensor in open space will show
        # noisy/varying readings (e.g., 2.5m, 3.1m, 2.8m) — NOT a flat
        # line at exactly 4.0m. Only a broken sensor will peg at exactly
        # max_range every single time.
        #
        # This is why we raised max_range from 2.0m to 4.0m: at 2.0m,
        # any open space beyond 2m looked identical to a broken sensor,
        # causing constant false "stuck" warnings.
        # =====================================================================
        self.stuck_count_l = 0
        self.stuck_count_r = 0
        self.STUCK_THRESHOLD = 100  # ~10 seconds at 10Hz before warning

        # Log the startup configuration
        self.get_logger().info(
            f"Virtual Bumper active: stop={self.stop_distance}m, "
            f"max_range={self.max_range}m, rate={self.publish_rate}Hz"
        )
        self.get_logger().info(
            f"Pin factory: {Device.pin_factory.__class__.__name__} (explicit)"
        )

        # =====================================================================
        # TIMER â€” triggers sensor reads at the configured rate
        # =====================================================================
        timer_period = 1.0 / self.publish_rate
        self.timer = self.create_timer(timer_period, self.check_safety)

    def check_safety(self):
        """
        Read both ultrasonic sensors, publish distances and safety flags.
        Called at publish_rate Hz by the timer.
        """
        # Default to max range (safe) if sensor is not available
        d_left = self.max_range
        d_right = self.max_range

        # -----------------------------------------------------------------
        # READ LEFT SENSOR
        # -----------------------------------------------------------------
        if self.sensor_left is not None:
            try:
                d_left = self.sensor_left.distance  # returns meters (0 to max_distance)
            except Exception:
                d_left = self.max_range  # fail-safe: assume clear

        # -----------------------------------------------------------------
        # READ RIGHT SENSOR
        # -----------------------------------------------------------------
        if self.sensor_right is not None:
            try:
                d_right = self.sensor_right.distance
            except Exception:
                d_right = self.max_range

        # -----------------------------------------------------------------
        # STUCK READING DETECTION
        # -----------------------------------------------------------------
        # A sensor permanently reading max_range is suspicious.
        # With max_range at 4m, a working sensor will show varying
        # readings even in open space (echoes off ceiling, walls, etc).
        # Only a truly broken sensor pegs at exactly max_range.
        # -----------------------------------------------------------------
        if d_left >= self.max_range - 0.01:
            self.stuck_count_l += 1
        else:
            self.stuck_count_l = 0  # reset on any valid reading

        if d_right >= self.max_range - 0.01:
            self.stuck_count_r += 1
        else:
            self.stuck_count_r = 0

        # Warn every STUCK_THRESHOLD readings (~5 seconds)
        if self.stuck_count_l > 0 and self.stuck_count_l % self.STUCK_THRESHOLD == 0:
            self.get_logger().warn(
                f"Left sensor stuck at {d_left:.2f}m for "
                f"{self.stuck_count_l} readings â€” check wiring or Blinka conflict"
            )

        if self.stuck_count_r > 0 and self.stuck_count_r % self.STUCK_THRESHOLD == 0:
            self.get_logger().warn(
                f"Right sensor stuck at {d_right:.2f}m for "
                f"{self.stuck_count_r} readings â€” check wiring or Blinka conflict"
            )

        # -----------------------------------------------------------------
        # PUBLISH DISTANCES (for dashboard)
        # -----------------------------------------------------------------
        self.pub_dist_l.publish(Float32(data=d_left))
        self.pub_dist_r.publish(Float32(data=d_right))

        # -----------------------------------------------------------------
        # SAFETY LOGIC
        # -----------------------------------------------------------------
        # Front is safe ONLY if BOTH sensors see no obstacle within
        # stop_distance. If either sensor is broken (stuck at max),
        # it reports "clear" â€” this is intentional because LiDAR is
        # the primary safety layer. We don't want a broken ultrasonic
        # to permanently block the rover.
        # -----------------------------------------------------------------
        is_left_clear = d_left > self.stop_distance
        is_right_clear = d_right > self.stop_distance
        is_front_safe = is_left_clear and is_right_clear

        # No rear sensors installed yet â€” assume safe
        is_rear_safe = True

        # Publish safety flags (consumed by wasd_teleop.py)
        self.pub_front_safe.publish(Bool(data=is_front_safe))
        self.pub_rear_safe.publish(Bool(data=is_rear_safe))


def main(args=None):
    rclpy.init(args=args)
    node = VirtualBumper()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # -----------------------------------------------------------------
        # CLEAN SHUTDOWN
        # -----------------------------------------------------------------
        # Close sensors to release GPIO pins properly.
        # If a sensor failed to initialize, it will be None â€” skip it.
        # -----------------------------------------------------------------
        if node.sensor_left is not None:
            node.sensor_left.close()
        if node.sensor_right is not None:
            node.sensor_right.close()

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
