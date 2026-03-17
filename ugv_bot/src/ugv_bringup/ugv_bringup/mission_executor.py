#!/usr/bin/env python3
"""
mission_executor.py - UGV02 Pre-Programmed Maneuver Executor

Reads a plain-text mission file containing a sequence of Drive (D:), Turn (T:),
and Goal (G:) commands, then executes them in order using CLOSED-LOOP CONTROL
from the EKF-filtered odometry and Nav2 autonomous navigation.

TWO NAVIGATION MODES:
=====================
This executor supports TWO distinct ways to move the rover:

  1. RELATIVE COMMANDS (D: and T:):
     Move relative to the rover's current position/heading.
     Uses direct cmd_vel control with EKF odometry feedback.
     Example: "D:2.0" = drive 2 meters forward from here.

  2. ABSOLUTE COMMANDS (G:):
     Navigate to absolute coordinates in the SLAM map frame.
     Uses Nav2's full navigation stack (path planning, obstacle avoidance).
     Example: "G:1.2, 2.3" = navigate to x=1.2, y=2.3 in the map.

  Relative commands are useful for precise geometric maneuvers (calibration
  squares, encoder tests, known-geometry corridors). Absolute commands are
  useful for mission planning with map coordinates (waypoint surveys,
  return-to-origin, named positions).

  Both can be freely mixed in the same mission file.

NAV2 GOAL COMMAND (G:):
=======================
The G: command sends a NavigateToPose goal to Nav2, which handles:
  - Path planning (SmacPlanner2D through the occupancy grid)
  - Path following (Regulated Pure Pursuit controller)
  - Obstacle avoidance (costmap-based)
  - Recovery behaviors (backup, spin, wait)

The goal is specified as map-frame coordinates:
  G:<x>, <y>           Navigate to (x, y), let Nav2 choose final heading
  G:<x>, <y>, <yaw>    Navigate to (x, y) and arrive facing <yaw> degrees

The yaw angle uses BEARING CONVENTION (same as T: commands):
  G:1.0, 2.0, 0      = arrive facing the rover's original forward direction
  G:1.0, 2.0, 90     = arrive facing 90° clockwise from original heading

If yaw is omitted, the goal orientation is set to the rover's current heading
at the time the G: command starts. This means Nav2 will try to approach the
goal roughly in the direction it's already facing.

TIMEOUT: G: commands use NAV2_GOAL_TIMEOUT (default 120s) instead of the
60-second COMMAND_TIMEOUT used by D:/T: commands, because Nav2 may need
to plan around obstacles, recover from stuck situations, and traverse
longer paths.

DRIVE AND TURN MECHANICS:
    This script uses the EXACT SAME motion profiles as wasd_teleop.py:
    - DRIVE: Constant speed at 0.3 m/s, angular.z = 0 (straight line)
    - TURN:  Arc turn at linear.x = 0.2, angular.z = 0.1 (both wheels forward)

    Arc turns are critical because pivot turns (wheels spinning opposite
    directions) draw too much current and can brownout the chassis battery.
    Arc turns keep both wheels rolling forward, drawing much less power.

    The only addition is a brief deceleration zone near the target to prevent
    overshoot. The rover drives/turns at full speed until close to the target,
    then slows slightly for the final approach.

MISSION FILE FORMAT:
    Lines starting with '#' are comments
    Blank lines are ignored

    D:<meters>    Drive forward (positive) or backward (negative)
    T:<degrees>   Turn left (negative) or right (positive)
    G:<x>, <y>             Navigate to absolute map coordinates (Nav2)
    G:<x>, <y>, <yaw_deg>  Navigate to map coordinates with target heading
    P:<seconds>   Pause for N seconds
    S:<m/s>       Set drive speed for all subsequent D: commands
    W:<seconds>   Wait for keypress (ENTER to continue, SPACEBAR/ESC to abort)
                  Value is max wait time in seconds. W:0 = wait forever.
    R:<count>     Repeat the mission. R:3 = repeat 3 more times (4 total runs).
                  R:0 = repeat indefinitely until manual abort.
                  MUST be the LAST command in the file.

EXAMPLE - Drive a 1m square 5 times total, slowly:
    S:0.15
    D:1.0
    T:-90
    D:1.0
    T:-90
    D:1.0
    T:-90
    D:1.0
    T:-90
    R:4

EXAMPLE - Navigate to three waypoints using Nav2:
    G:1.0, 0.0
    P:2.0
    G:1.0, 1.0
    P:2.0
    G:0.0, 0.0

EXAMPLE - Mixed mode (relative drive, then Nav2 waypoints):
    # Drive out of the starting bay
    D:1.5
    T:-90
    D:0.5
    # Now use Nav2 for the survey waypoints
    G:3.0, 2.0
    G:5.0, 2.0
    G:5.0, 0.0
    # Return to origin
    G:0.0, 0.0

EXAMPLE - Sensor placement mission (semi-interactive):
    D:2.0
    W:0
    # Operator places sensor, presses ENTER to continue
    D:3.0
    W:0
    # Operator places second sensor
    D:2.0

SIGN CONVENTIONS:
    D:+  = Forward          D:-  = Backward
    T:+  = Turn RIGHT (CW)  T:-  = Turn LEFT (CCW)

    NOTE: In ROS 2, positive angular velocity = counter-clockwise (left).
    This script uses BEARING convention for mission files:
        T:+90  = turn 90° to the RIGHT  (clockwise)
        T:-90  = turn 90° to the LEFT   (counter-clockwise)
    The script internally converts to ROS convention when publishing cmd_vel.

    G: coordinates are in the SLAM map frame (standard ROS X-forward, Y-left).
    G: yaw uses BEARING convention: positive = clockwise.

USAGE (inside Docker):
    ros2 run ugv_bringup mission_executor --ros-args -p mission_file:=/path/to/mission.txt

EMERGENCY STOP:
    Press SPACEBAR at any time to immediately stop the rover and abort.
    Press ESC to do the same.
    Press Ctrl-C to do the same.

    The abort sequence floods cmd_vel with zero-velocity commands for 1 full
    second at 20Hz to GUARANTEE the rover stops, regardless of timing or
    message delivery issues. For G: commands, the Nav2 goal is also cancelled.

    This is your deadman switch. Keep the terminal focused and your thumb
    near the spacebar whenever running a mission.

REQUIREMENTS:
    - serial_bridge.py must be running (motor control + odometry)
    - EKF must be running (robot_localization provides /odometry/filtered)
    - BNO085 IMU should be running (feeds the EKF for accurate heading)
    - SLAM Toolbox must be running (provides map→odom TF and /map)
    - Nav2 must be running (for G: commands — not needed for D:/T: only)
    - Safety nodes are respected automatically via serial_bridge.py

Author: Daniel Nugroho
Date: February 2026
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from action_msgs.msg import GoalStatus

import math
import time
import os
import sys
import signal
import select
import termios
import tty

# =============================================================================
# NAV2 ACTION IMPORT
# =============================================================================
# NavigateToPose is the standard Nav2 action for single-goal navigation.
# The action client sends a goal pose (in map frame) and Nav2 handles
# everything: planning, path following, obstacle avoidance, recovery.
#
# This import will fail if ros-jazzy-navigation2 is not installed.
# That's intentional — if you don't have Nav2 installed and you try to
# use a G: command, the node will crash with a clear import error rather
# than failing silently.
from nav2_msgs.action import NavigateToPose

# =============================================================================
# SHARED IMPORTS (Phase 1 refactor)
# =============================================================================
# Motion and control constants were previously defined locally (42 lines).
# Now imported from shared constants to stay in sync with wasd_teleop,
# straight_test, and square_test.
#
# yaw_from_quaternion replaces 4 lines of inlined quaternion-to-yaw math.
# normalize_angle replaces 3-line atan2(sin,cos) patterns used twice.
# euler_to_quaternion is NEW here — used to set the goal orientation for
# Nav2's NavigateToPose action (converts yaw angle to quaternion).
from ugv_bringup.utils.math_helpers import (
    yaw_from_quaternion, normalize_angle, euler_to_quaternion
)
from ugv_bringup.utils.constants import (
    # Motion profiles (matched to wasd_teleop)
    SPEED_FORWARD,              # Was DRIVE_SPEED = 0.3
    SPEED_REVERSE,              # Was DRIVE_SPEED_REV = 0.3
    ARC_LINEAR,                 # Was ARC_FWD = 0.2
    ARC_ANGULAR,                # Was ARC_TURN = 0.1
    # Control parameters
    DRIVE_TOLERANCE,            # Was 0.03
    DRIVE_SLOW_ZONE,            # Was 0.15
    DRIVE_SLOW_SPEED,           # Was 0.10
    TURN_TOLERANCE_DEG,         # Was TURN_TOLERANCE = 2.0
    TURN_SLOW_ZONE_DEG,         # Was TURN_SLOW_ZONE = 10.0
    TURN_SLOW_LINEAR,           # Was TURN_SLOW_FWD = 0.10
    TURN_SLOW_ANGULAR,          # Was TURN_SLOW_ANG = 0.05
    # Timing
    SETTLE_TIME,                # Was 0.5
    COMMAND_TIMEOUT,            # Was 60.0
    CONTROL_RATE_HZ,            # Was LOOP_RATE = 20
    # Topics
    TOPIC_CMD_VEL,              # 'cmd_vel'
    TOPIC_ODOM_FILTERED,        # '/odometry/filtered'
    # Frame names
    FRAME_MAP,                  # 'map'
)


# =============================================================================
# NAV2-SPECIFIC CONSTANTS
# =============================================================================
# These are specific to the Nav2 integration and don't belong in the shared
# constants.py because no other node uses them.

NAV2_GOAL_TIMEOUT = 120.0
"""
Maximum time in seconds to wait for a Nav2 goal to complete.

Nav2 navigation can take much longer than direct D:/T: commands because:
  - Path planning through the costmap may take a few seconds
  - The rover may need to navigate around obstacles
  - Recovery behaviors (backup, spin, wait) add time
  - Longer paths at 0.2-0.3 m/s simply take more time

120 seconds allows the rover to travel ~24-36 meters at cruise speed
with time for planning and one recovery attempt. Increase this for
very long waypoint missions or dense obstacle fields.
"""

NAV2_ACTION_NAME = 'navigate_to_pose'
"""
The Nav2 action server name. This is the default used by bt_navigator.
Do not change this unless you've reconfigured Nav2's action server name.
"""

NAV2_SERVER_WAIT_TIMEOUT = 10.0
"""
How long to wait for the Nav2 action server to become available (seconds).
If Nav2 hasn't finished its lifecycle bringup within this time, the G:
command will fail. Increase this if your Pi 5 is slow to start Nav2.
"""


class MissionExecutor(Node):
    """
    ROS 2 Node that reads a mission file and executes drive/turn/goal
    sequences.

    Uses the same motion profiles as wasd_teleop.py for D:/T: commands.
    Uses Nav2 NavigateToPose action for G: commands.
    Closed-loop feedback from EKF determines when D:/T: targets are reached.
    Nav2's goal checker determines when G: targets are reached.
    """

    def __init__(self):
        super().__init__('mission_executor')

        # =====================================================================
        # PARAMETERS
        # =====================================================================
        self.declare_parameter('mission_file', '')
        self.declare_parameter('drive_speed', SPEED_FORWARD)
        self.declare_parameter('drive_tolerance', DRIVE_TOLERANCE)
        self.declare_parameter('turn_tolerance', TURN_TOLERANCE_DEG)

        # Read parameters
        mission_file = self.get_parameter('mission_file').value
        self.drive_speed = self.get_parameter('drive_speed').value
        self.drive_tolerance = self.get_parameter('drive_tolerance').value
        self.turn_tolerance_deg = self.get_parameter('turn_tolerance').value

        # =====================================================================
        # VALIDATE & PARSE MISSION FILE
        # =====================================================================
        if not mission_file:
            self.get_logger().error(
                'No mission file specified! Use: '
                '--ros-args -p mission_file:=/path/to/mission.txt'
            )
            raise SystemExit(1)

        if not os.path.isfile(mission_file):
            self.get_logger().error(f'Mission file not found: {mission_file}')
            raise SystemExit(1)

        self.commands, self.repeat_count = self.parse_mission_file(mission_file)
        if not self.commands:
            self.get_logger().error('Mission file is empty or has no valid commands!')
            raise SystemExit(1)

        # =====================================================================
        # DETECT IF NAV2 IS NEEDED
        # =====================================================================
        # Only create the Nav2 action client if the mission contains G:
        # commands. This means D:/T:-only missions work without Nav2 running,
        # preserving backward compatibility with the pre-Nav2 system.
        self.has_nav2_goals = any(
            cmd['type'] == 'GOAL' for cmd in self.commands
        )

        # =====================================================================
        # DISPLAY PARSED MISSION
        # =====================================================================
        self.get_logger().info(
            f'=== MISSION LOADED: {len(self.commands)} commands ==='
        )
        for i, cmd in enumerate(self.commands):
            self.log_command_summary(i, cmd)

        # Display repeat info
        if self.repeat_count == 0:
            self.get_logger().info('  REPEAT: indefinitely (until manual abort)')
        elif self.repeat_count > 0:
            total_runs = self.repeat_count + 1
            self.get_logger().info(
                f'  REPEAT: {self.repeat_count} more times '
                f'({total_runs} total runs)'
            )
        # repeat_count == -1 means no repeat (single run)

        if self.has_nav2_goals:
            self.get_logger().info(
                '  NAV2: Required (mission contains G: commands)'
            )

        # =====================================================================
        # ROS 2 INTERFACES
        # =====================================================================
        self.pub_cmd = self.create_publisher(Twist, TOPIC_CMD_VEL, 10)

        self.sub_odom = self.create_subscription(
            Odometry, TOPIC_ODOM_FILTERED, self.odom_callback, 10
        )

        # =====================================================================
        # NAV2 ACTION CLIENT (only if needed)
        # =====================================================================
        # The action client is created in a separate callback group so that
        # goal feedback and result callbacks don't block the main control
        # loop timer. This prevents deadlocks where the timer callback
        # waits for a goal result that can't be delivered because the
        # timer callback is blocking the executor.
        self._nav2_client = None
        self._nav2_goal_handle = None
        self._nav2_result_status = None   # None = in progress, else GoalStatus
        self._nav2_feedback_msg = None    # Latest feedback from Nav2

        if self.has_nav2_goals:
            nav2_cb_group = MutuallyExclusiveCallbackGroup()
            self._nav2_client = ActionClient(
                self,
                NavigateToPose,
                NAV2_ACTION_NAME,
                callback_group=nav2_cb_group
            )

        # =====================================================================
        # STATE
        # =====================================================================
        # Current robot pose from EKF
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.odom_received = False

        # Mission execution state
        self.current_command_index = 0
        # States: IDLE, DRIVING, TURNING, NAVIGATING, PAUSING, WAITING,
        #         SETTLING, LOOP_SETTLING, DONE
        #
        # NAVIGATING is NEW — it means a Nav2 goal is active and we're
        # waiting for Nav2 to report success, failure, or cancellation.
        self.command_state = 'IDLE'

        # Per-command tracking
        self.cmd_start_x = 0.0
        self.cmd_start_y = 0.0
        self.cmd_start_yaw = 0.0
        self.cmd_target = 0.0       # Target distance (m) or angle (rad)
        self.cmd_start_time = 0.0
        self.pause_until = 0.0
        self.turn_direction = 1.0   # +1.0 = CCW (left), -1.0 = CW (right)
                                    # Locked at command start, never changes mid-turn

        # Speed override: starts at parameter value, can be changed by S: command
        self.active_drive_speed = self.drive_speed

        # Wait-for-key state
        self.wait_timeout = 0.0     # 0 = wait forever, >0 = max wait seconds
        self.wait_start_time = 0.0
        self._enter_pressed = False

        # Repeat tracking
        self.current_loop = 1       # Which loop run we're on (1-indexed)
        self.total_loops = 1        # Total number of loops to execute
        if self.repeat_count == 0:
            self.total_loops = -1   # -1 = infinite
        elif self.repeat_count > 0:
            self.total_loops = self.repeat_count + 1

        # Record the initial pose for closure error calculation
        # Set once when the FIRST loop starts, never reset
        self.mission_start_x = 0.0
        self.mission_start_y = 0.0
        self.mission_start_yaw = 0.0
        self.mission_started = False
        self.mission_start_time = 0.0

        # =====================================================================
        # KEYBOARD SETUP
        # =====================================================================
        self.keyboard_active = False
        self.original_terminal_settings = None
        self.abort_requested = False

        if sys.stdin.isatty():
            try:
                self.original_terminal_settings = termios.tcgetattr(sys.stdin)
                tty.setcbreak(sys.stdin.fileno())
                self.keyboard_active = True
                self.get_logger().info(
                    'Keyboard active: SPACEBAR/ESC/Q = abort, '
                    'ENTER = continue (during W: commands)'
                )
            except Exception as e:
                self.get_logger().warn(
                    f'Could not set up keyboard input: {e}. '
                    f'Use Ctrl-C for emergency stop.'
                )
        else:
            self.get_logger().warn(
                'No interactive terminal detected. Use Ctrl-C for emergency stop.'
            )

        # Register signal handlers
        signal.signal(signal.SIGINT, self._signal_handler)
        signal.signal(signal.SIGTERM, self._signal_handler)

        # =====================================================================
        # CONTROL LOOP - 20 Hz (matched to serial_bridge)
        # =====================================================================
        self.timer = self.create_timer(1.0 / CONTROL_RATE_HZ, self.control_loop)

        self.get_logger().info(
            f'Waiting for EKF odometry on {TOPIC_ODOM_FILTERED} ...'
        )

    # =========================================================================
    # DISPLAY HELPERS
    # =========================================================================
    def log_command_summary(self, index, cmd):
        """Log a single command's summary during mission load."""
        prefix = f'  [{index + 1}]'
        if cmd['type'] == 'DRIVE':
            direction = 'FWD' if cmd['value'] > 0 else 'REV'
            self.get_logger().info(
                f'{prefix} DRIVE  {abs(cmd["value"]):.3f}m {direction}'
            )
        elif cmd['type'] == 'TURN':
            direction = 'RIGHT' if cmd['value'] > 0 else 'LEFT'
            self.get_logger().info(
                f'{prefix} TURN   {abs(cmd["value"]):.1f}° {direction}'
            )
        elif cmd['type'] == 'GOAL':
            # G: commands store (x, y, yaw_rad_or_None) as a tuple
            gx, gy, gyaw = cmd['value']
            if gyaw is not None:
                yaw_deg = math.degrees(gyaw)
                self.get_logger().info(
                    f'{prefix} GOAL   ({gx:.3f}, {gy:.3f}) '
                    f'heading {yaw_deg:.1f}° [Nav2]'
                )
            else:
                self.get_logger().info(
                    f'{prefix} GOAL   ({gx:.3f}, {gy:.3f}) '
                    f'heading=current [Nav2]'
                )
        elif cmd['type'] == 'PAUSE':
            self.get_logger().info(f'{prefix} PAUSE  {cmd["value"]:.1f}s')
        elif cmd['type'] == 'SPEED':
            self.get_logger().info(f'{prefix} SPEED  {cmd["value"]:.2f} m/s')
        elif cmd['type'] == 'WAIT':
            if cmd['value'] == 0:
                self.get_logger().info(f'{prefix} WAIT   (press ENTER, no timeout)')
            else:
                self.get_logger().info(
                    f'{prefix} WAIT   (press ENTER, timeout {cmd["value"]:.1f}s)'
                )

    # =========================================================================
    # EMERGENCY STOP & KEYBOARD HANDLING
    # =========================================================================
    def _signal_handler(self, signum, frame):
        """
        Called when Ctrl-C (SIGINT) or SIGTERM is received.
        Sets the abort flag so the control loop handles it cleanly.
        """
        self.abort_requested = True

    def check_abort_keys(self):
        """
        Non-blocking check for ABORT keypresses only.
        Returns True if an abort key was detected.

        Abort keys: SPACEBAR, ESC, Q, Ctrl-C
        NOTE: ENTER is NOT an abort key -- it's used by W: commands.
              If ENTER is detected, it's stored in self._enter_pressed
              for the wait handler to pick up.
        """
        if not self.keyboard_active:
            return False

        try:
            rlist, _, _ = select.select([sys.stdin], [], [], 0)
            if rlist:
                key_data = os.read(sys.stdin.fileno(), 1024)
                if key_data:
                    for byte in key_data:
                        if byte in (
                            0x20,       # SPACEBAR
                            0x1b,       # ESC
                            0x03,       # Ctrl-C
                            ord('q'),
                            ord('Q'),
                        ):
                            return True
                        # ENTER key: store for W: command handler
                        if byte in (0x0a, 0x0d):  # LF or CR
                            self._enter_pressed = True
        except Exception:
            pass

        return False

    def check_enter_key(self):
        """
        Check if ENTER was pressed. Used by W: command handler.
        The actual key detection happens in check_abort_keys() which runs
        every cycle. This just reads and clears the flag.
        """
        if self._enter_pressed:
            self._enter_pressed = False
            return True
        return False

    def emergency_stop(self, reason='ABORT'):
        """
        IMMEDIATELY stop the rover and hold it stopped.

        Floods cmd_vel with zero-velocity commands at 20Hz for 1 full second.
        This guarantees the rover stops regardless of message timing.

        If a Nav2 goal is active, it is also cancelled to prevent Nav2
        from resuming motion after the stop commands stop flowing.
        """
        self.get_logger().warn(f'!!! {reason} - EMERGENCY STOP !!!')

        # --- Cancel any active Nav2 goal FIRST ---
        # This must happen before we flood stop commands, because Nav2
        # might try to resume sending cmd_vel if we don't cancel.
        self._cancel_nav2_goal()

        self.get_logger().warn('Flooding cmd_vel with stop commands for 1 second...')

        # Cancel the control loop timer
        self.timer.cancel()

        # Flood stop commands for 1 second at 20Hz
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        for i in range(20):
            self.pub_cmd.publish(twist)
            time.sleep(0.05)

        self.get_logger().warn('Rover stopped. Mission aborted.')

        # Report where we stopped
        if self.mission_started:
            dx = self.current_x - self.mission_start_x
            dy = self.current_y - self.mission_start_y
            dist = math.sqrt(dx**2 + dy**2)
            cmd_num = self.current_command_index + 1
            total = len(self.commands)
            loop_str = self.get_loop_string()
            self.get_logger().info(
                f'Aborted at command [{cmd_num}/{total}] {loop_str}. '
                f'Position: ({self.current_x:.3f}, {self.current_y:.3f}), '
                f'{dist:.3f}m from origin.'
            )
            # Still report closure on abort -- it's useful data
            self.report_closure()

        self.restore_terminal()
        self.command_state = 'DONE'
        raise SystemExit(0)

    def restore_terminal(self):
        """Restore terminal to its original settings (cooked mode)."""
        if self.original_terminal_settings is not None:
            try:
                termios.tcsetattr(
                    sys.stdin, termios.TCSADRAIN, self.original_terminal_settings
                )
            except Exception:
                pass

    # =========================================================================
    # MISSION FILE PARSER
    # =========================================================================
    def parse_mission_file(self, filepath):
        """
        Parse a plain-text mission file into a list of command dictionaries.

        Returns:
            (commands, repeat_count)
            commands: list of {'type': str, 'value': float or tuple}
            repeat_count: -1 = no repeat, 0 = infinite, >0 = N more times

        Command types:
            DRIVE  value = meters (positive=forward, negative=backward)
            TURN   value = degrees (positive=right/CW, negative=left/CCW)
            GOAL   value = (x, y, yaw_rad_or_None) tuple
            PAUSE  value = seconds
            SPEED  value = m/s (new drive speed for subsequent D: commands)
            WAIT   value = seconds (0 = wait forever until ENTER)
        """
        commands = []
        repeat_count = -1  # Default: no repeat (single run)

        with open(filepath, 'r') as f:
            for line_num, raw_line in enumerate(f, start=1):
                line = raw_line.strip()
                if not line or line.startswith('#'):
                    continue

                if ':' not in line:
                    self.get_logger().warn(
                        f'Line {line_num}: Invalid format "{line}" '
                        f'(expected X:value)'
                    )
                    continue

                cmd_type, _, value_str = line.partition(':')
                cmd_type = cmd_type.strip().upper()
                value_str = value_str.strip()

                # ---- G: command needs special parsing (comma-separated) ----
                if cmd_type == 'G':
                    goal = self._parse_goal_value(value_str, line_num)
                    if goal is not None:
                        commands.append({'type': 'GOAL', 'value': goal})
                    continue

                # ---- All other commands: single float value ----
                try:
                    value = float(value_str)
                except ValueError:
                    self.get_logger().warn(
                        f'Line {line_num}: Cannot parse "{value_str}" as number'
                    )
                    continue

                if cmd_type == 'D':
                    commands.append({'type': 'DRIVE', 'value': value})
                elif cmd_type == 'T':
                    commands.append({'type': 'TURN', 'value': value})
                elif cmd_type == 'P':
                    commands.append({'type': 'PAUSE', 'value': value})
                elif cmd_type == 'S':
                    # Speed override: validate range
                    if value <= 0 or value > 1.0:
                        self.get_logger().warn(
                            f'Line {line_num}: Speed {value} out of range '
                            f'(must be 0 < S <= 1.0 m/s). Ignoring.'
                        )
                        continue
                    commands.append({'type': 'SPEED', 'value': value})
                elif cmd_type == 'W':
                    # Wait for key: value is timeout in seconds (0 = forever)
                    if value < 0:
                        self.get_logger().warn(
                            f'Line {line_num}: Wait time cannot be negative. '
                            f'Using 0 (wait forever).'
                        )
                        value = 0
                    commands.append({'type': 'WAIT', 'value': value})
                elif cmd_type == 'R':
                    # Repeat: must be non-negative integer
                    repeat_count = int(value)
                    if repeat_count < 0:
                        self.get_logger().warn(
                            f'Line {line_num}: Repeat count cannot be negative. '
                            f'Using 0 (infinite).'
                        )
                        repeat_count = 0
                    # R: is consumed here, NOT added to commands list.
                    # It's metadata about the mission, not an executable command.
                else:
                    self.get_logger().warn(
                        f'Line {line_num}: Unknown command "{cmd_type}" '
                        f'(expected D, T, G, P, S, W, or R)'
                    )

        return commands, repeat_count

    def _parse_goal_value(self, value_str, line_num):
        """
        Parse the value portion of a G: command.

        Accepts:
            "1.0, 2.0"          -> (1.0, 2.0, None)   [yaw = current heading]
            "1.0, 2.0, 90"      -> (1.0, 2.0, -1.571) [yaw in radians, ROS convention]
            "1.0,2.0"           -> (1.0, 2.0, None)    [spaces optional]
            "1.0 2.0"           -> (1.0, 2.0, None)    [space-separated also works]

        The yaw angle uses BEARING convention (matching T: commands):
            +90 = 90° clockwise (right)
            -90 = 90° counter-clockwise (left)
        It's converted to ROS convention (positive = CCW) internally, just
        like T: commands flip the sign.

        Returns:
            (x, y, yaw_radians_or_None) tuple, or None if parsing fails.
        """
        # Replace commas with spaces, then split on whitespace
        parts = value_str.replace(',', ' ').split()

        if len(parts) < 2:
            self.get_logger().warn(
                f'Line {line_num}: G: command needs at least x and y. '
                f'Got "{value_str}". '
                f'Format: G:<x>, <y>  or  G:<x>, <y>, <yaw_deg>'
            )
            return None

        try:
            gx = float(parts[0])
            gy = float(parts[1])
        except ValueError:
            self.get_logger().warn(
                f'Line {line_num}: Cannot parse G: coordinates '
                f'"{parts[0]}", "{parts[1]}" as numbers'
            )
            return None

        # Optional third parameter: yaw in degrees (bearing convention)
        gyaw_rad = None
        if len(parts) >= 3:
            try:
                yaw_deg = float(parts[2])
                # Convert bearing convention (+ = CW) to ROS (+ = CCW)
                # Same sign flip as T: commands
                gyaw_rad = -math.radians(yaw_deg)
            except ValueError:
                self.get_logger().warn(
                    f'Line {line_num}: Cannot parse G: yaw '
                    f'"{parts[2]}" as number. Using current heading.'
                )
                gyaw_rad = None

        return (gx, gy, gyaw_rad)

    # =========================================================================
    # ODOMETRY CALLBACK
    # =========================================================================
    def odom_callback(self, msg):
        """
        Receive EKF-filtered pose. This is our closed-loop feedback.
        Called at ~30Hz by the EKF node.
        """
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

        # yaw_from_quaternion imported from ugv_bringup.utils.math_helpers
        self.current_yaw = yaw_from_quaternion(msg.pose.pose.orientation)

        if not self.odom_received:
            self.odom_received = True
            self.get_logger().info(
                f'EKF online. Position: ({self.current_x:.3f}, '
                f'{self.current_y:.3f}), '
                f'heading: {math.degrees(self.current_yaw):.1f}°'
            )

    # =========================================================================
    # MAIN CONTROL LOOP (20 Hz)
    # =========================================================================
    def control_loop(self):
        """
        State machine that executes the mission one command at a time.
        Runs at 20Hz to match the serial_bridge control loop.
        """
        # === ABORT CHECK (ALWAYS FIRST) ===
        if self.check_abort_keys():
            self.emergency_stop('KEYBOARD ABORT (spacebar/esc/q)')
            return

        if self.abort_requested:
            self.emergency_stop('SIGNAL ABORT (Ctrl-C)')
            return

        if not self.odom_received:
            return

        # --- START MISSION ---
        if self.command_state == 'IDLE':
            # Record starting pose ONCE for the entire mission (all loops)
            self.mission_start_x = self.current_x
            self.mission_start_y = self.current_y
            self.mission_start_yaw = self.current_yaw
            self.mission_started = True
            self.mission_start_time = time.time()

            loop_str = self.get_loop_string()
            self.get_logger().info(f'=== MISSION STARTING {loop_str} ===')
            self.get_logger().info(
                f'Origin: ({self.mission_start_x:.4f}, '
                f'{self.mission_start_y:.4f}), '
                f'heading: {math.degrees(self.mission_start_yaw):.1f}°'
            )
            self.start_next_command()
            return

        # --- MISSION COMPLETE ---
        if self.command_state == 'DONE':
            return

        # --- SETTLING BETWEEN COMMANDS ---
        if self.command_state == 'SETTLING':
            self.publish_stop()
            if time.time() >= self.pause_until:
                self.start_next_command()
            return

        # --- SETTLING BETWEEN LOOPS ---
        if self.command_state == 'LOOP_SETTLING':
            self.publish_stop()
            if time.time() >= self.pause_until:
                self.start_new_loop()
            return

        # --- PAUSING ---
        if self.command_state == 'PAUSING':
            self.publish_stop()
            if time.time() >= self.pause_until:
                self.get_logger().info('  Pause complete.')
                self.finish_current_command()
            return

        # --- WAITING FOR KEYPRESS ---
        if self.command_state == 'WAITING':
            self.publish_stop()
            self.execute_wait()
            return

        # --- NAV2 GOAL IN PROGRESS ---
        if self.command_state == 'NAVIGATING':
            self.execute_nav2_goal()
            return

        # --- TIMEOUT CHECK (for D: and T: commands only) ---
        elapsed = time.time() - self.cmd_start_time
        if elapsed > COMMAND_TIMEOUT:
            self.get_logger().warn(
                f'  TIMEOUT after {COMMAND_TIMEOUT:.0f}s! Aborting command.'
            )
            self.publish_stop()
            self.finish_current_command()
            return

        # --- EXECUTE CURRENT COMMAND ---
        if self.command_state == 'DRIVING':
            self.execute_drive()
        elif self.command_state == 'TURNING':
            self.execute_turn()

    # =========================================================================
    # LOOP / REPEAT HELPERS
    # =========================================================================
    def get_loop_string(self):
        """Return a human-readable string describing the current loop."""
        if self.total_loops == 1:
            return ''  # Single run, no loop info needed
        elif self.total_loops == -1:
            return f'(loop {self.current_loop}/∞)'
        else:
            return f'(loop {self.current_loop}/{self.total_loops})'

    def start_new_loop(self):
        """
        Reset command index and speed to start a new loop iteration.
        Does NOT reset the mission origin -- closure is measured from
        the very first start to the very last finish.
        """
        self.current_loop += 1
        self.current_command_index = 0
        # Reset drive speed to the parameter default at the start of each loop.
        # Any S: commands in the mission will override it again.
        self.active_drive_speed = self.drive_speed

        loop_str = self.get_loop_string()
        self.get_logger().info(f'--- Starting {loop_str} ---')
        self.start_next_command()

    def should_repeat(self):
        """Check if we should start another loop iteration."""
        if self.total_loops == -1:
            # Infinite repeat
            return True
        elif self.current_loop < self.total_loops:
            # More loops remaining
            return True
        return False

    # =========================================================================
    # COMMAND LIFECYCLE
    # =========================================================================
    def start_next_command(self):
        """Begin the next command, or handle loop repeat, or finish."""
        if self.current_command_index >= len(self.commands):
            # All commands in this loop are done. Repeat?
            if self.should_repeat():
                self.pause_until = time.time() + SETTLE_TIME
                self.command_state = 'LOOP_SETTLING'
                return
            else:
                self.complete_mission()
                return

        cmd = self.commands[self.current_command_index]
        cmd_num = self.current_command_index + 1
        total = len(self.commands)
        loop_str = self.get_loop_string()
        self.cmd_start_time = time.time()

        if cmd['type'] == 'DRIVE':
            distance = cmd['value']
            direction = 'FWD' if distance > 0 else 'REV'
            self.get_logger().info(
                f'[{cmd_num}/{total}] {loop_str} '
                f'DRIVE {abs(distance):.3f}m {direction} '
                f'@ {self.active_drive_speed:.2f} m/s'
            )
            self.cmd_start_x = self.current_x
            self.cmd_start_y = self.current_y
            self.cmd_target = distance  # signed
            self.command_state = 'DRIVING'

        elif cmd['type'] == 'TURN':
            angle_deg = cmd['value']
            direction = 'RIGHT' if angle_deg > 0 else 'LEFT'
            self.get_logger().info(
                f'[{cmd_num}/{total}] {loop_str} '
                f'TURN {abs(angle_deg):.1f}° {direction}'
            )
            self.cmd_start_yaw = self.current_yaw
            # Sign flip: mission T:+90 (right/CW) -> -π/2 rad (CW in ROS)
            self.cmd_target = -math.radians(angle_deg)

            # Lock turn direction to prevent 180° ambiguity
            if self.cmd_target >= 0:
                self.turn_direction = 1.0    # CCW (left in ROS)
            else:
                self.turn_direction = -1.0   # CW (right in ROS)

            self.command_state = 'TURNING'

        elif cmd['type'] == 'GOAL':
            gx, gy, gyaw_rad = cmd['value']

            # If no yaw specified, use the rover's current heading
            if gyaw_rad is None:
                gyaw_rad = self.current_yaw
                yaw_source = 'current'
            else:
                yaw_source = f'{math.degrees(-gyaw_rad):.1f}° bearing'

            self.get_logger().info(
                f'[{cmd_num}/{total}] {loop_str} '
                f'GOAL ({gx:.3f}, {gy:.3f}) yaw={yaw_source} [Nav2]'
            )

            # Record where we started this goal (for distance reporting)
            self.cmd_start_x = self.current_x
            self.cmd_start_y = self.current_y

            # Send the goal to Nav2
            success = self._send_nav2_goal(gx, gy, gyaw_rad)
            if success:
                self.command_state = 'NAVIGATING'
            else:
                # Nav2 not available or goal rejected — skip this command
                self.get_logger().error(
                    '  Nav2 goal FAILED to send. Skipping command.'
                )
                self.finish_current_command()

        elif cmd['type'] == 'PAUSE':
            seconds = cmd['value']
            self.get_logger().info(
                f'[{cmd_num}/{total}] {loop_str} PAUSE {seconds:.1f}s'
            )
            self.pause_until = time.time() + seconds
            self.command_state = 'PAUSING'

        elif cmd['type'] == 'SPEED':
            new_speed = cmd['value']
            old_speed = self.active_drive_speed
            self.active_drive_speed = new_speed
            self.get_logger().info(
                f'[{cmd_num}/{total}] {loop_str} '
                f'SPEED {old_speed:.2f} -> {new_speed:.2f} m/s'
            )
            # Speed change is instantaneous, advance immediately
            self.finish_current_command()

        elif cmd['type'] == 'WAIT':
            timeout = cmd['value']
            if timeout == 0:
                self.get_logger().info(
                    f'[{cmd_num}/{total}] {loop_str} '
                    f'WAIT for ENTER (no timeout) ...'
                )
            else:
                self.get_logger().info(
                    f'[{cmd_num}/{total}] {loop_str} '
                    f'WAIT for ENTER (timeout {timeout:.1f}s) ...'
                )
            self.wait_timeout = timeout
            self.wait_start_time = time.time()
            self._enter_pressed = False
            self.command_state = 'WAITING'

    def finish_current_command(self):
        """Mark current command done, insert settle time before the next."""
        self.current_command_index += 1
        self.pause_until = time.time() + SETTLE_TIME
        self.command_state = 'SETTLING'

    def complete_mission(self):
        """Report closure error and shut down."""
        self.publish_stop()
        self.command_state = 'DONE'
        self.report_closure()
        self.restore_terminal()

        # Cancel the control loop timer — nothing left to do.
        # Without this, the MultiThreadedExecutor keeps spinning
        # the 20Hz timer forever, ignoring Ctrl-C because the DONE
        # state just returns without triggering shutdown.
        self.timer.cancel()
        raise SystemExit(0)

    def report_closure(self):
        """
        Report closure error: the displacement and heading difference
        between the mission start and the current position.

        Measured from the FIRST loop's start to the LAST loop's end,
        giving total accumulated drift across all repetitions.
        """
        dx = self.current_x - self.mission_start_x
        dy = self.current_y - self.mission_start_y
        closure_dist = math.sqrt(dx**2 + dy**2)

        # normalize_angle imported from ugv_bringup.utils.math_helpers
        heading_error = math.degrees(
            normalize_angle(self.current_yaw - self.mission_start_yaw)
        )

        elapsed = time.time() - self.mission_start_time
        minutes = int(elapsed // 60)
        seconds = elapsed % 60

        self.get_logger().info('=' * 60)
        self.get_logger().info('MISSION COMPLETE')
        self.get_logger().info('=' * 60)

        if self.total_loops != 1:
            self.get_logger().info(
                f'Loops completed: {self.current_loop}'
            )

        self.get_logger().info(f'Total time:      {minutes}m {seconds:.1f}s')
        self.get_logger().info(
            f'Final position:  ({self.current_x:.4f}, {self.current_y:.4f}) m'
        )
        self.get_logger().info(
            f'Final heading:   {math.degrees(self.current_yaw):.2f}°'
        )
        self.get_logger().info('-' * 60)
        self.get_logger().info('CLOSURE ERROR (relative to origin)')
        self.get_logger().info(
            f'  dX:       {dx:+.4f} m'
        )
        self.get_logger().info(
            f'  dY:       {dy:+.4f} m'
        )
        self.get_logger().info(
            f'  Distance: {closure_dist:.4f} m ({closure_dist * 100:.1f} cm)'
        )
        self.get_logger().info(
            f'  Heading:  {heading_error:+.2f}°'
        )
        self.get_logger().info('=' * 60)

    # =========================================================================
    # DRIVE CONTROLLER
    # =========================================================================
    def execute_drive(self):
        """
        Drive straight using the same profile as WASD teleop 'W'/'S' keys.

        Constant speed with a brief slow zone near the target.
        Uses self.active_drive_speed which can be changed by S: commands.
        """
        dx = self.current_x - self.cmd_start_x
        dy = self.current_y - self.cmd_start_y
        distance_traveled = math.sqrt(dx**2 + dy**2)

        target_abs = abs(self.cmd_target)
        remaining = target_abs - distance_traveled

        # === TARGET REACHED ===
        if remaining <= self.drive_tolerance:
            self.publish_stop()
            error_cm = remaining * 100.0
            self.get_logger().info(
                f'  ✔ Drive done. '
                f'Traveled {distance_traveled:.3f}m / {target_abs:.3f}m '
                f'(error: {error_cm:.1f}cm)'
            )
            self.finish_current_command()
            return

        # === SELECT SPEED ===
        if remaining < DRIVE_SLOW_ZONE:
            speed = DRIVE_SLOW_SPEED
        else:
            speed = self.active_drive_speed

        # Apply direction
        if self.cmd_target < 0:
            speed = -speed

        # === PUBLISH ===
        twist = Twist()
        twist.linear.x = speed
        twist.angular.z = 0.0
        self.pub_cmd.publish(twist)

    # =========================================================================
    # TURN CONTROLLER
    # =========================================================================
    def execute_turn(self):
        """
        Arc turn using the same profile as WASD teleop 'A'/'D' keys.

        Uses ARC TURNS (not pivot turns) to prevent brownout.
        Direction is locked at command start to prevent 180° ambiguity.
        """
        # How far have we turned from the start?
        # normalize_angle imported from ugv_bringup.utils.math_helpers
        delta_yaw = normalize_angle(self.current_yaw - self.cmd_start_yaw)

        target_magnitude = abs(self.cmd_target)
        turned_so_far = abs(delta_yaw)
        remaining_deg = math.degrees(target_magnitude - turned_so_far)

        # === TARGET REACHED ===
        if remaining_deg <= self.turn_tolerance_deg:
            self.publish_stop()
            self.get_logger().info(
                f'  ✔ Turn done. Remaining error: {remaining_deg:.1f}°'
            )
            self.finish_current_command()
            return

        # === OVERSHOOT DETECTION ===
        if turned_so_far > target_magnitude + math.radians(self.turn_tolerance_deg):
            self.publish_stop()
            overshoot_deg = math.degrees(turned_so_far - target_magnitude)
            self.get_logger().warn(
                f'  ⚠ Turn overshoot by {overshoot_deg:.1f}°, stopping.'
            )
            self.finish_current_command()
            return

        # === SELECT ARC SPEED ===
        if remaining_deg < TURN_SLOW_ZONE_DEG:
            fwd_speed = TURN_SLOW_LINEAR
            ang_speed = TURN_SLOW_ANGULAR
        else:
            fwd_speed = ARC_LINEAR
            ang_speed = ARC_ANGULAR

        # Apply locked direction
        ang_cmd = ang_speed * self.turn_direction

        # === PUBLISH ===
        twist = Twist()
        twist.linear.x = fwd_speed
        twist.angular.z = ang_cmd
        self.pub_cmd.publish(twist)

    # =========================================================================
    # NAV2 GOAL CONTROLLER
    # =========================================================================
    def _send_nav2_goal(self, x, y, yaw_rad):
        """
        Send a NavigateToPose goal to the Nav2 action server.

        This is a NON-BLOCKING call. The goal is sent asynchronously and
        the result is checked in execute_nav2_goal() on every control loop
        tick.

        Args:
            x:       Goal X coordinate in map frame (meters)
            y:       Goal Y coordinate in map frame (meters)
            yaw_rad: Goal heading in radians (ROS convention: + = CCW)

        Returns:
            True if the goal was accepted by Nav2, False otherwise.
        """
        if self._nav2_client is None:
            self.get_logger().error(
                '  Nav2 action client not created! '
                'This mission has G: commands but Nav2 was not initialized.'
            )
            return False

        # --- Wait for the Nav2 action server to be available ---
        self.get_logger().info(
            f'  Waiting for Nav2 action server '
            f'({NAV2_ACTION_NAME})...'
        )
        if not self._nav2_client.wait_for_server(
            timeout_sec=NAV2_SERVER_WAIT_TIMEOUT
        ):
            self.get_logger().error(
                f'  Nav2 action server not available after '
                f'{NAV2_SERVER_WAIT_TIMEOUT}s! '
                f'Is Nav2 running? Check lifecycle_manager_navigation.'
            )
            return False

        # --- Build the goal pose ---
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = FRAME_MAP
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.position.z = 0.0

        # Convert yaw to quaternion for the goal orientation
        # euler_to_quaternion imported from ugv_bringup.utils.math_helpers
        q = euler_to_quaternion(0.0, 0.0, yaw_rad)
        goal_msg.pose.pose.orientation = q

        # --- Send the goal asynchronously ---
        self._nav2_result_status = None
        self._nav2_feedback_msg = None

        self.get_logger().info(
            f'  Sending Nav2 goal: ({x:.3f}, {y:.3f}) '
            f'yaw={math.degrees(yaw_rad):.1f}° (ROS)'
        )

        send_goal_future = self._nav2_client.send_goal_async(
            goal_msg,
            feedback_callback=self._nav2_feedback_callback
        )
        send_goal_future.add_done_callback(self._nav2_goal_response_callback)

        return True

    def _nav2_goal_response_callback(self, future):
        """
        Called when Nav2 accepts or rejects our goal.

        This runs in the executor's callback thread, NOT in the timer
        callback. It sets self._nav2_goal_handle which is read by
        the control loop.
        """
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error('  Nav2 REJECTED the goal!')
            self._nav2_result_status = GoalStatus.STATUS_ABORTED
            return

        self.get_logger().info('  Nav2 ACCEPTED the goal. Navigating...')
        self._nav2_goal_handle = goal_handle

        # Request the result asynchronously
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._nav2_result_callback)

    def _nav2_result_callback(self, future):
        """
        Called when Nav2 finishes (succeeded, aborted, or canceled).

        This runs in the executor's callback thread. It sets
        self._nav2_result_status which is read by the control loop
        in execute_nav2_goal().
        """
        result = future.result()
        self._nav2_result_status = result.status
        self._nav2_goal_handle = None

    def _nav2_feedback_callback(self, feedback_msg):
        """
        Called periodically by Nav2 with navigation progress.

        Stores the latest feedback for display by execute_nav2_goal().
        The feedback contains:
          - current_pose: where the rover is now
          - distance_remaining: meters to goal
          - navigation_time: how long Nav2 has been navigating
          - estimated_time_remaining: ETA
          - number_of_recoveries: how many recovery behaviors triggered
        """
        self._nav2_feedback_msg = feedback_msg.feedback

    def _cancel_nav2_goal(self):
        """
        Cancel any active Nav2 goal.

        Called during emergency stop to ensure Nav2 stops trying to
        drive the rover after we've flooded stop commands.
        """
        if self._nav2_goal_handle is not None:
            self.get_logger().info('  Cancelling active Nav2 goal...')
            try:
                cancel_future = self._nav2_goal_handle.cancel_goal_async()
                # We don't wait for the cancel result — emergency stops
                # can't afford to block. The stop command flood will
                # override Nav2's cmd_vel anyway.
                _ = cancel_future
            except Exception as e:
                self.get_logger().warn(
                    f'  Could not cancel Nav2 goal: {e}'
                )
            self._nav2_goal_handle = None

    def execute_nav2_goal(self):
        """
        Check the status of an active Nav2 goal.

        Called every control loop tick while command_state == 'NAVIGATING'.
        Does NOT publish cmd_vel — Nav2 handles that directly.

        Checks for:
          1. Nav2 goal completed (succeeded, failed, or cancelled)
          2. Goal timeout (NAV2_GOAL_TIMEOUT exceeded)
          3. Periodic progress reporting from Nav2 feedback
        """
        # --- Check if Nav2 has finished ---
        if self._nav2_result_status is not None:
            status = self._nav2_result_status

            if status == GoalStatus.STATUS_SUCCEEDED:
                # Calculate how far the rover traveled for this goal
                dx = self.current_x - self.cmd_start_x
                dy = self.current_y - self.cmd_start_y
                dist = math.sqrt(dx**2 + dy**2)
                elapsed = time.time() - self.cmd_start_time

                self.get_logger().info(
                    f'  ✔ Nav2 goal SUCCEEDED. '
                    f'Traveled {dist:.3f}m in {elapsed:.1f}s. '
                    f'Position: ({self.current_x:.3f}, {self.current_y:.3f})'
                )
                self.finish_current_command()

            elif status == GoalStatus.STATUS_ABORTED:
                self.get_logger().warn(
                    '  ✘ Nav2 goal ABORTED (planner failed or '
                    'recovery exhausted). Skipping to next command.'
                )
                self.publish_stop()
                self.finish_current_command()

            elif status == GoalStatus.STATUS_CANCELED:
                self.get_logger().warn(
                    '  ✘ Nav2 goal CANCELLED. Skipping to next command.'
                )
                self.publish_stop()
                self.finish_current_command()

            else:
                # Unknown status — treat as failure
                self.get_logger().warn(
                    f'  ✘ Nav2 goal ended with status {status}. '
                    f'Skipping to next command.'
                )
                self.publish_stop()
                self.finish_current_command()

            return

        # --- Check for timeout ---
        elapsed = time.time() - self.cmd_start_time
        if elapsed > NAV2_GOAL_TIMEOUT:
            self.get_logger().warn(
                f'  ✘ Nav2 goal TIMEOUT after {NAV2_GOAL_TIMEOUT:.0f}s! '
                f'Cancelling and skipping.'
            )
            self._cancel_nav2_goal()
            self.publish_stop()
            self.finish_current_command()
            return

        # --- Periodic progress reporting (every ~5 seconds) ---
        # Only report if we have feedback, and throttle to avoid spam.
        # We use the elapsed time modulo to report every ~5 seconds.
        if self._nav2_feedback_msg is not None:
            feedback = self._nav2_feedback_msg
            # Report roughly every 5 seconds (100 ticks at 20Hz)
            tick_count = int(elapsed * CONTROL_RATE_HZ)
            if tick_count % (5 * CONTROL_RATE_HZ) == 0 and tick_count > 0:
                dist_remaining = feedback.distance_remaining
                recoveries = feedback.number_of_recoveries
                self.get_logger().info(
                    f'  ... Nav2 navigating: '
                    f'{dist_remaining:.2f}m remaining, '
                    f'{elapsed:.0f}s elapsed, '
                    f'{recoveries} recoveries'
                )

    # =========================================================================
    # WAIT CONTROLLER
    # =========================================================================
    def execute_wait(self):
        """
        Wait for the operator to press ENTER to continue.

        If timeout > 0, auto-continues after timeout seconds.
        If timeout == 0, waits indefinitely until ENTER.

        SPACEBAR/ESC/Q still trigger emergency stop (handled by
        check_abort_keys() which runs before this method).
        """
        # Check for ENTER key
        if self.check_enter_key():
            self.get_logger().info('  ✔ ENTER pressed, continuing.')
            self.finish_current_command()
            return

        # Check timeout
        if self.wait_timeout > 0:
            elapsed = time.time() - self.wait_start_time
            if elapsed >= self.wait_timeout:
                self.get_logger().info(
                    f'  ✔ Wait timed out after {self.wait_timeout:.1f}s, '
                    f'continuing.'
                )
                self.finish_current_command()
                return

    # =========================================================================
    # UTILITY
    # =========================================================================
    def publish_stop(self):
        """Publish zero velocity. Called once per control cycle."""
        twist = Twist()
        twist.linear.x = 0.0
        twist.angular.z = 0.0
        self.pub_cmd.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MissionExecutor()
        # Use MultiThreadedExecutor so that Nav2 action callbacks
        # (goal response, result, feedback) can execute while the
        # timer callback (control_loop) is running. Without this,
        # the single-threaded executor would deadlock: the timer
        # callback waits for _nav2_result_status to change, but
        # the result callback can't run because the timer callback
        # is blocking the executor.
        from rclpy.executors import MultiThreadedExecutor
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        executor.spin()
    except SystemExit:
        pass
    except KeyboardInterrupt:
        if node is not None:
            try:
                node.emergency_stop('KEYBOARD INTERRUPT (Ctrl-C fallback)')
            except SystemExit:
                pass
    finally:
        if node is not None:
            node.restore_terminal()
            try:
                twist = Twist()
                twist.linear.x = 0.0
                twist.angular.z = 0.0
                node.pub_cmd.publish(twist)
                node.destroy_node()
            except Exception:
                pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
