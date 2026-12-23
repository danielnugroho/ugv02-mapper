#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import sys, select, termios, tty
import time
import os  # Added for low-level buffer reading

# =============================================================================
# SHARED IMPORTS (Phase 1 refactor)
# =============================================================================
# Motion constants were previously defined locally in this file (4 values).
# Now imported from shared constants to stay in sync with mission_executor,
# square_test, and straight_test.
from ugv_bringup.utils.constants import (
    SPEED_REVERSE,
    SPEED_FORWARD,              # 0.3 m/s — straight line speed
    ARC_LINEAR,                 # 0.2 m/s — forward component during arc turns
    ARC_ANGULAR,                # 0.1 rad/s — angular component during arc turns
    SPEED_PIVOT,                # 0.4 rad/s — full pivot turn speed (Q/E keys)
    TOPIC_CMD_VEL,              # 'cmd_vel'
)

# ANTI-STUTTER TIMEOUT
# This is to avoid 0.5s continuous keypress delay imposed by the OS
TIMEOUT = 0.6

msg = """
---------------------------
   TRUE ARC TELEOP (FIXED)
---------------------------
    Q   W   E
    A   S   D

(Hold Key to Move)

W : Forward
S : Backward
A : Arc Left  (Gentle Turn)
D : Arc Right (Gentle Turn)
Q : Pivot Left  (One-Sided, Inner Wheel Stationary)
E : Pivot Right (One-Sided, Inner Wheel Stationary)

CTRL-C: Quit
---------------------------
"""

class WASDTeleop(Node):
    def __init__(self):
        super().__init__('wasd_teleop')
        self.publisher_ = self.create_publisher(Twist, TOPIC_CMD_VEL, 10)
        self.settings = termios.tcgetattr(sys.stdin)

    def run(self):
        print(msg)
        
        last_key = ''
        last_time = time.time()
        
        target_linear = 0.0
        target_angular = 0.0

        # Set terminal to raw mode immediately
        tty.setraw(sys.stdin.fileno())

        try:
            while rclpy.ok():
                current_key = ''
                
                # --- BUFFER DRAINING FIX ---
                # Check if data is available on stdin
                rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
                
                if rlist:
                    try:
                        # Read up to 1024 bytes at once to drain the buffer
                        key_data = os.read(sys.stdin.fileno(), 1024)
                        if key_data:
                            # Decode and grab only the VERY LAST character
                            decoded = key_data.decode('utf-8', errors='ignore')
                            if len(decoded) > 0:
                                current_key = decoded[-1]
                    except OSError:
                        pass

                now = time.time()

                # Update state if a new key was actually pressed
                if current_key != '':
                    last_key = current_key
                    last_time = now
                
                # Memory Check (Deadman Switch)
                # If no fresh key is seen within TIMEOUT, stop the robot.
                if (now - last_time) < TIMEOUT:
                    active_key = last_key
                else:
                    active_key = ''

                # --- CONTROL LOGIC ---
                if active_key == 'w':
                    target_linear = SPEED_FORWARD
                    target_angular = 0.0
                elif active_key == 's':
                    target_linear = -SPEED_REVERSE
                    target_angular = 0.0
                
                # TRUE ARC TURNS
                elif active_key == 'a':
                    target_linear = ARC_LINEAR
                    target_angular = ARC_ANGULAR   # Positive Z = Left
                elif active_key == 'd':
                    target_linear = ARC_LINEAR
                    target_angular = -ARC_ANGULAR  # Negative Z = Right

                # PIVOT TURNS (Q/E)
                # Send pure angular (lin=0). The serial_bridge converts this
                # to a one-sided pivot (inner wheel stationary, outer drives)
                # to prevent brownout. Full pivot was tested and confirmed
                # to brownout the ESP32 every time.
                #
                # At SPEED_PIVOT = 0.4 rad/s, serial_bridge produces:
                #   Pivot left:  L = 0.0, R = 0.8 (outer drives forward)
                #   Pivot right: L = 0.8, R = 0.0 (outer drives forward)
                elif active_key == 'q':
                    target_linear = 0.0
                    target_angular = SPEED_PIVOT    # Positive Z = Left
                elif active_key == 'e':
                    target_linear = 0.0
                    target_angular = -SPEED_PIVOT   # Negative Z = Right
                
                # CTRL-C Handling
                elif current_key == '\x03': 
                    break
                else:
                    target_linear = 0.0
                    target_angular = 0.0

                # Publish Twist
                twist = Twist()
                twist.linear.x = float(target_linear)
                twist.angular.z = float(target_angular)
                self.publisher_.publish(twist)

                # Small sleep to prevent 100% CPU usage
                time.sleep(0.05)

        except Exception as e:
            # We cannot print easily in raw mode, so we pass
            pass

        finally:
            # STOP ROBOT
            twist = Twist()
            twist.linear.x = 0.0; twist.angular.z = 0.0
            self.publisher_.publish(twist)
            
            # RESTORE TERMINAL
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
            print("\nTeleop Exited.")

def main(args=None):
    rclpy.init(args=args)
    node = WASDTeleop()
    node.run()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
