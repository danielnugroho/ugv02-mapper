#!/usr/bin/env python3
"""
ugv_dashboard.py - UGV02 Curses-Based Monitoring Dashboard

PURPOSE:
========
Real-time terminal dashboard for monitoring rover health, power systems,
navigation data, and obstacle detection. Uses curses for a non-scrolling
display that updates at ~10 Hz (100ms refresh).

DISPLAYS:
=========
  Column 1 â€” System Health: CPU temp, load, disk, RAM, WiFi signal, uptime
  Column 2 â€” Dual Power: chassis battery (ESP32) + brain battery (INA219)
  Column 3 â€” Navigation: heading, odometry, sonar distances, LiDAR distances

POWER MONITORING:
=================
  Chassis battery: Voltage queried from ESP32 via JSON telemetry.
                   Current/power not available (no shunt on chassis).
  Brain battery:   Voltage, current, and power from INA219 on I2C bus.
                   The INA219 sits on the Waveshare UPS Module 3S.

USAGE:
======
  ros2 run ugv_bringup ugv_dashboard

  Press 'Q' to quit cleanly.

Author: Daniel Nugroho
Date: February 2026
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32, Bool
from nav_msgs.msg import Odometry
import curses
import json
import subprocess
import math
import shutil
import os
import time
from datetime import datetime, timedelta

# --- TF2 imports for SLAM-corrected position lookup ---
# The EKF publishes odom→base_link (dead reckoning).
# SLAM publishes map→odom (correction).
# To get the SLAM-corrected position, we must look up the FULL transform
# chain: map→base_link = map→odom * odom→base_link.
# This requires TF2's buffer + listener, NOT a topic subscription.
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time

# =============================================================================
# SHARED IMPORTS (Phase 1 refactor)
# =============================================================================
# INA219 driver was previously embedded inline (88 lines, lines 15-103).
# Now imported from its own module for reusability.
# Battery and topic constants imported from shared constants.
from ugv_bringup.drivers.ina219 import INA219
from ugv_bringup.rover_config import DASHBOARD
from ugv_bringup.stop_distances import STOPS
from ugv_bringup.utils.constants import (
    BATTERY_3S_MIN_V,               # 9.0V â€” empty threshold
    BATTERY_3S_RANGE_V,             # 3.6V â€” voltage swing (empty to full)
    TOPIC_TELEMETRY,                # 'ugv/telemetry'
    TOPIC_ODOM_FILTERED,            # '/odometry/filtered' - EKF position
    TOPIC_SAFETY_DIST_LEFT,         # 'safety/dist_left'
    TOPIC_SAFETY_DIST_RIGHT,        # 'safety/dist_right'
    TOPIC_SAFETY_LIDAR_FRONT,       # 'safety/min_front_dist'
    TOPIC_SAFETY_LIDAR_REAR,        # 'safety/min_rear_dist'
    TOPIC_SAFETY_LIDAR_LEFT,        # 'safety/min_left_dist'
    TOPIC_SAFETY_LIDAR_RIGHT,       # 'safety/min_right_dist'
    TOPIC_SAFETY_FRONT,             # 'safety/front_clear'
    TOPIC_SAFETY_REAR,              # 'safety/rear_clear'
    FRAME_MAP,                      # 'map' - SLAM map origin frame
    FRAME_BASE_LINK,                # 'base_link' - robot body frame
)


# --- MAIN DASHBOARD NODE ---

class UGVDashboard(Node):
    def __init__(self):
        super().__init__('ugv_dashboard')
        self.subscription = self.create_subscription(
            String, TOPIC_TELEMETRY, self.telemetry_callback, 10
        )
        
        # --- SONAR SUBSCRIPTIONS ---
        self.sub_dist_l = self.create_subscription(
            Float32, TOPIC_SAFETY_DIST_LEFT, self.cb_dist_l, 10
        )
        self.sub_dist_r = self.create_subscription(
            Float32, TOPIC_SAFETY_DIST_RIGHT, self.cb_dist_r, 10
        )

        # --- LIDAR SUBSCRIPTIONS ---
        self.sub_lidar_front = self.create_subscription(
            Float32, TOPIC_SAFETY_LIDAR_FRONT, self.cb_lidar_front, 10
        )
        self.sub_lidar_rear = self.create_subscription(
            Float32, TOPIC_SAFETY_LIDAR_REAR, self.cb_lidar_rear, 10
        )
        self.sub_lidar_left = self.create_subscription(
            Float32, TOPIC_SAFETY_LIDAR_LEFT, self.cb_lidar_left, 10
        )
        self.sub_lidar_right = self.create_subscription(
            Float32, TOPIC_SAFETY_LIDAR_RIGHT, self.cb_lidar_right, 10
        )
        self.sub_front_clear = self.create_subscription(
            Bool, TOPIC_SAFETY_FRONT, self.cb_front_clear, 10
        )
        self.sub_rear_clear = self.create_subscription(
            Bool, TOPIC_SAFETY_REAR, self.cb_rear_clear, 10
        )

        # --- POSITION SUBSCRIPTION (EKF-fused odometry) ---
        # Subscribes to the EKF-filtered odometry topic which provides
        # the rover's X, Y, Z position in the ODOM frame only.
        # This is dead-reckoning: wheel encoders + IMU gyro integrated.
        # It does NOT include SLAM corrections (map→odom transform).
        self.sub_position = self.create_subscription(
            Odometry, TOPIC_ODOM_FILTERED, self.cb_position, 10
        )

        # --- TF2 BUFFER & LISTENER (for SLAM-corrected position) ---
        # To get the SLAM-corrected position, we need the full TF chain:
        #   map → odom → base_link
        #
        # The EKF publishes odom→base_link (dead reckoning).
        # SLAM publishes map→odom (correction factor).
        # Combined: map→base_link = the rover's true position in the map.
        #
        # This CANNOT be read from any topic — it requires a TF lookup.
        # The Buffer collects all TF broadcasts; the Listener runs a
        # background thread to keep it updated.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Initialize INA219 (Computer Battery)
        # INA219 imported from ugv_bringup.drivers.ina219
        self.ina219_connected = False
        try:
            self.ina = INA219(i2c_bus=DASHBOARD['ina219_bus'], addr=DASHBOARD['ina219_address'])
            self.ina219_connected = True
        except Exception as e:
            self.get_logger().warn(f"INA219 not found: {e}")

        # Data storage
        self.telem_data = {
            "odom_l": 0, "odom_r": 0,
            "accel": (0,0,0), "gyro": (0,0,0), "mag": (0,0,0),
            "heading": 0.0
        }
        
        # Power Data (Dual Battery)
        self.power_data = {
            "chassis": {"v": 0.0, "i": None, "w": None, "pct": 0}, # ESP32
            "brain":   {"v": 0.0, "i": 0.0,  "w": 0.0,  "pct": 0}  # INA219
        }

        self.sys_data = {
            "cpu_temp": 0.0, "cpu_usage": 0.0, 
            "rssi": -100.0, "ip": "0.0.0.0",
            "disk_free": "0G", "ram_pct": 0, "throttled": "0x0",
            "uptime": "0:00:00"
        }
        
        # Sonar sensor data
        self.sensor_data = {
            "dist_l": 2.0, "dist_r": 2.0
        }

        # Position data from EKF-filtered odometry (ODOM frame only)
        # This is dead-reckoning — it drifts without SLAM correction.
        # X, Y, Z in meters relative to the odom origin.
        self.position_data = {
            "x": 0.0, "y": 0.0, "z": 0.0
        }

        # Position data from SLAM (MAP frame — the corrected truth)
        # This is the full map→base_link TF lookup result.
        # When SLAM is running and loop closures fire, this stays accurate
        # even as the EKF (odom frame) position drifts.
        # "available" tracks whether SLAM TF is being published.
        self.slam_position = {
            "x": 0.0, "y": 0.0, "z": 0.0, "available": False
        }
        
        # LiDAR sensor data
        self.lidar_data = {
            "front": 12.0,  # Default to max range
            "rear": 12.0,
            "left": 12.0,
            "right": 12.0,
            "front_clear": True,
            "rear_clear": True
        }
        
        self.prev_cpu_total = 0
        self.prev_cpu_idle = 0

        # Create a timer for reading I2C (don't block main loop too often)
        self.create_timer(1.0, self.update_power_stats)

    # --- SONAR CALLBACKS ---
    def cb_dist_l(self, msg): self.sensor_data["dist_l"] = msg.data
    def cb_dist_r(self, msg): self.sensor_data["dist_r"] = msg.data

    # --- LIDAR CALLBACKS ---
    def cb_lidar_front(self, msg): self.lidar_data["front"] = msg.data
    def cb_lidar_rear(self, msg): self.lidar_data["rear"] = msg.data
    def cb_lidar_left(self, msg): self.lidar_data["left"] = msg.data
    def cb_lidar_right(self, msg): self.lidar_data["right"] = msg.data
    def cb_front_clear(self, msg): self.lidar_data["front_clear"] = msg.data
    def cb_rear_clear(self, msg): self.lidar_data["rear_clear"] = msg.data

    # --- POSITION CALLBACK (EKF — odom frame only) ---
    # Extracts X, Y, Z from the EKF-filtered Odometry message.
    # IMPORTANT: This position is in the ODOM frame — dead reckoning only.
    # It does NOT include SLAM's map→odom correction. This will drift.
    def cb_position(self, msg):
        self.position_data["x"] = msg.pose.pose.position.x
        self.position_data["y"] = msg.pose.pose.position.y
        self.position_data["z"] = msg.pose.pose.position.z

    def update_slam_position(self):
        """
        Look up the SLAM-corrected position via TF2.

        Queries the full transform chain: map → base_link.
        This combines:
          - SLAM's map→odom correction (eliminates drift)
          - EKF's odom→base_link (smooth local motion)

        Result: the rover's true position in the map frame.

        This is called once per dashboard refresh (~10 Hz). If SLAM
        is not running (no map→odom TF available), the lookup fails
        silently and the dashboard shows "NO SLAM" instead of coordinates.

        Surveyor analogy:
          - EKF position = raw traverse coordinates (accumulate error)
          - SLAM position = adjusted coordinates (network-adjusted)
        """
        try:
            # Look up map→base_link at the latest available time.
            # Time(0) means "give me the most recent transform available"
            # rather than demanding a transform at a specific timestamp.
            transform = self.tf_buffer.lookup_transform(
                FRAME_MAP,          # Target frame (where we want the position)
                FRAME_BASE_LINK,    # Source frame (the rover body)
                Time()              # Time(0) = latest available
            )
            # Extract the translation (position) from the transform.
            # This is the rover's X,Y,Z in the map frame — SLAM-corrected.
            t = transform.transform.translation
            self.slam_position["x"] = t.x
            self.slam_position["y"] = t.y
            self.slam_position["z"] = t.z
            self.slam_position["available"] = True
        except Exception:
            # TF lookup fails if:
            #   1. SLAM is not running (no map→odom TF published)
            #   2. TF buffer hasn't received enough data yet (startup)
            #   3. Transform is too old (SLAM node crashed/stalled)
            # In all cases, mark SLAM position as unavailable.
            self.slam_position["available"] = False

    def telemetry_callback(self, msg):
        try:
            data = json.loads(msg.data)
            
            # --- CHASSIS POWER (ESP32) ---
            # ESP32 usually sends voltage as integer (e.g. 1200 for 12.00V) or float
            raw_v = float(data.get("v", 0))
            if raw_v > 100: raw_v = raw_v / 100.0 # Fix scaling if needed
            
            self.power_data["chassis"]["v"] = raw_v
            
            # Calc Chassis % (3S Li-Ion: uses shared battery constants)
            pct = (raw_v - BATTERY_3S_MIN_V) / BATTERY_3S_RANGE_V * 100
            self.power_data["chassis"]["pct"] = max(0, min(100, pct))

            # --- ODOM & IMU ---
            self.telem_data["odom_l"] = data.get("odl", 0)
            self.telem_data["odom_r"] = data.get("odr", 0)

            self.telem_data["accel"] = (data.get("ax", 0), data.get("ay", 0), data.get("az", 0))
            self.telem_data["gyro"]  = (data.get("gx", 0), data.get("gy", 0), data.get("gz", 0))
            self.telem_data["mag"]   = (data.get("mx", 0), data.get("my", 0), data.get("mz", 0))

            heading_deg = math.degrees(math.atan2(data.get("my", 0), data.get("mx", 0)))
            if heading_deg < 0: heading_deg += 360
            self.telem_data["heading"] = heading_deg

        except: pass

    def update_power_stats(self):
        # Read INA219 (Brain Power)
        if self.ina219_connected:
            try:
                v = self.ina.get_bus_voltage()
                i_a = self.ina.get_current()
                w = self.ina.get_power()
                
                # Calc Brain % (3S Li-Ion: uses shared battery constants)
                p = (v - BATTERY_3S_MIN_V) / BATTERY_3S_RANGE_V * 100
                
                self.power_data["brain"]["v"] = v
                self.power_data["brain"]["i"] = i_a  # Already in Amps from new driver
                self.power_data["brain"]["w"] = w
                self.power_data["brain"]["pct"] = max(0, min(100, p))
            except Exception:
                pass

    def get_system_stats(self):
        # 1. CPU TEMP
        try:
            with open('/sys/class/thermal/thermal_zone0/temp', 'r') as f:
                self.sys_data["cpu_temp"] = int(f.read()) / 1000.0
        except: pass

        # 2. CPU USAGE
        try:
            with open('/proc/stat', 'r') as f:
                fields = [float(x) for x in f.readline().strip().split()[1:]]
                total = sum(fields)
                idle = fields[3] + fields[4]
                if self.prev_cpu_total > 0:
                    delta_total = total - self.prev_cpu_total
                    delta_idle = idle - self.prev_cpu_idle
                    if delta_total > 0:
                        self.sys_data["cpu_usage"] = 100.0 * (1.0 - delta_idle / delta_total)
                self.prev_cpu_total = total
                self.prev_cpu_idle = idle
        except: pass
        
        # 3. IP ADDRESS
        try:
            self.sys_data["ip"] = subprocess.check_output(['hostname', '-I']).decode().split()[0]
        except: pass
        
        # 4. WIFI SIGNAL
        try:
            with open('/proc/net/wireless', 'r') as f:
                for line in f:
                    if "wlan" in line: # Grab any wlan interface
                        parts = line.split()
                        self.sys_data["rssi"] = float(parts[3].replace('.', ''))
        except: pass

        # 5. DISK & RAM
        try:
            total, used, free = shutil.disk_usage("/")
            self.sys_data["disk_free"] = f"{free // (2**30)}G"
        except: pass

        try:
            with open('/proc/meminfo', 'r') as f:
                lines = f.readlines()
                mem_total = int(lines[0].split()[1])
                mem_avail = int(lines[2].split()[1])
                self.sys_data["ram_pct"] = int(100 * (1 - (mem_avail / mem_total)))
        except: pass

        # 6. THROTTLING
        try:
            ret = subprocess.check_output(['vcgencmd', 'get_throttled']).decode().strip()
            self.sys_data["throttled"] = ret.split('=')[1]
        except: self.sys_data["throttled"] = "Err"

        # 7. UPTIME
        try:
            with open('/proc/uptime', 'r') as f:
                uptime_seconds = float(f.readline().split()[0])
                self.sys_data["uptime"] = str(timedelta(seconds=int(uptime_seconds))).split('.')[0]
        except: pass

def draw_screen(stdscr, node):
    node.get_system_stats()
    # --- Update SLAM position from TF tree ---
    # This must be called each frame to get the latest map→base_link.
    node.update_slam_position()
    stdscr.erase()
    rows, cols = stdscr.getmaxyx()
    
    # --- HEADER ---
    stdscr.addstr(0, 2, "UGV02 GEOSPATIAL ROVER", curses.A_REVERSE | curses.A_BOLD)
    if cols > 50:
        now_str = datetime.now().strftime("%H:%M:%S")
        stdscr.addstr(0, cols - 12, f" {now_str} ", curses.A_REVERSE | curses.A_BOLD)
    
    # --- COL 1: SYSTEM HEALTH ---
    stdscr.addstr(2, 2, "--- SYSTEM ---", curses.A_BOLD)
    
    temp = node.sys_data['cpu_temp']
    usage = node.sys_data['cpu_usage']
    
    t_attr = curses.A_BLINK | curses.A_BOLD if temp > DASHBOARD['temperature_warning_c'] else curses.A_NORMAL
    u_attr = curses.A_BOLD if usage > DASHBOARD['cpu_warning_pct'] else curses.A_NORMAL

    stdscr.addstr(3, 2, f"CPU Temp : {temp:.1f} C", t_attr)
    stdscr.addstr(4, 2, f"CPU Load : {usage:.1f} %", u_attr)
    stdscr.addstr(5, 2, f"Disk Free: {node.sys_data['disk_free']}")
    stdscr.addstr(6, 2, f"RAM Usage: {node.sys_data['ram_pct']}%")
    
    rssi = node.sys_data['rssi']
    r_attr = curses.A_BLINK if rssi < -80 else curses.A_NORMAL
    stdscr.addstr(7, 2, f"WiFi Sig : {rssi} dBm", r_attr)
    stdscr.addstr(8, 2, f"IP Addr  : {node.sys_data['ip']}")
    stdscr.addstr(9, 2, f"Up Time  : {node.sys_data['uptime']}")

    # --- COL 1: POSITION (below SYSTEM) ---
    # Shows TWO position readings:
    #   1. SLAM (map frame) — the corrected, authoritative position
    #      This is what the rover's position actually is in the map.
    #   2. EKF (odom frame)  — raw dead reckoning for comparison
    #      This drifts over time. Comparing it to SLAM shows how much
    #      drift SLAM is correcting.
    #
    # DRIFT = Euclidean distance between EKF and SLAM positions.
    # If drift is high, either:
    #   - SLAM loop closures are working well (correcting large EKF error)
    #   - Or SLAM is accumulating its own drift (loop closures not firing)
    # To distinguish: drive back to origin and check SLAM position.

    slam = node.slam_position
    ekf_x = node.position_data["x"]
    ekf_y = node.position_data["y"]
    ekf_z = node.position_data["z"]

    stdscr.addstr(11, 2, "--- POSITION (MAP) ---", curses.A_BOLD)
    if slam["available"]:
        # SLAM is running — show map-frame coordinates (the truth)
        stdscr.addstr(12, 2, f"X : {slam['x']:+8.2f} m")
        stdscr.addstr(13, 2, f"Y : {slam['y']:+8.2f} m")
        stdscr.addstr(14, 2, f"Z : {slam['z']:+8.2f} m")

        # Show EKF (odom-frame) position for comparison
        stdscr.addstr(16, 2, "--- POSITION (ODOM) ---", curses.A_BOLD)
        stdscr.addstr(17, 2, f"X : {ekf_x:+8.2f} m")
        stdscr.addstr(18, 2, f"Y : {ekf_y:+8.2f} m")

        # Calculate drift: how far EKF has wandered from SLAM's estimate.
        # This is the 2D Euclidean distance between the two position estimates.
        # Large drift = SLAM is making big corrections to odometry.
        # Growing drift over time = normal (odometry always drifts).
        # If SLAM position also drifts at origin = loop closure problem.
        drift = math.sqrt(
            (ekf_x - slam['x'])**2 + (ekf_y - slam['y'])**2
        )
        # Highlight drift if it exceeds 50cm — indicates significant
        # odometry error accumulation that SLAM is correcting.
        d_attr = curses.A_BOLD if drift > 0.5 else curses.A_NORMAL
        stdscr.addstr(19, 2, f"Drift: {drift:.2f} m", d_attr)
    else:
        # SLAM not running — fall back to EKF-only display
        stdscr.addstr(12, 2, "NO SLAM TF", curses.A_BLINK)
        stdscr.addstr(13, 2, f"X : {ekf_x:+8.2f} m")
        stdscr.addstr(14, 2, f"Y : {ekf_y:+8.2f} m")
        stdscr.addstr(15, 2, f"Z : {ekf_z:+8.2f} m")

    # --- COL 2: POWER SYSTEMS ---
    c2 = 32
    if cols > c2 + 20:
        stdscr.addstr(2, c2, "--- POWER ---", curses.A_BOLD)
        
        # CHASSIS (DRIVE)
        ch = node.power_data["chassis"]
        c_pct = ch["pct"]
        c_attr = curses.A_BOLD
        if c_pct < DASHBOARD['battery_warning_pct']: c_attr |= curses.A_BLINK | curses.A_REVERSE

        stdscr.addstr(3, c2, "DRIVE (Motors)", curses.A_UNDERLINE)
        stdscr.addstr(4, c2, f"Volt : {ch['v']:.2f} V")
        stdscr.addstr(5, c2, f"Curr : -") # Not avail from ESP32
        stdscr.addstr(6, c2, f"Pwr  : -")
        stdscr.addstr(7, c2, f"Batt : {c_pct:.1f} %", c_attr)

        # BRAIN (RPI 5)
        br = node.power_data["brain"]
        b_pct = br["pct"]
        b_attr = curses.A_BOLD
        if b_pct < DASHBOARD['battery_warning_pct']: b_attr |= curses.A_BLINK | curses.A_REVERSE
        
        stdscr.addstr(9, c2, "BRAIN (Pi 5)", curses.A_UNDERLINE)
        stdscr.addstr(10, c2, f"Volt : {br['v']:.2f} V")
        stdscr.addstr(11, c2, f"Curr : {br['i']:.3f} A")
        stdscr.addstr(12, c2, f"Pwr  : {br['w']:.2f} W")
        stdscr.addstr(13, c2, f"Batt : {b_pct:.1f} %", b_attr)

    # --- COL 3: NAVIGATION ---
    c3 = 60
    if cols > c3 + 20:
        stdscr.addstr(2, c3, "--- NAV & SENSE ---", curses.A_BOLD)
        
        h = node.telem_data['heading']
        stdscr.addstr(3, c3, f"Heading: {h:.1f} deg", curses.A_REVERSE)
        
        stdscr.addstr(5, c3, f"Odom L : {node.telem_data['odom_l']}")
        stdscr.addstr(6, c3, f"Odom R : {node.telem_data['odom_r']}")

        # --- SONAR ---
        dl = node.sensor_data['dist_l']
        dr = node.sensor_data['dist_r']
        
        dl_attr = curses.A_REVERSE | curses.A_BLINK if STOPS.sonar_blocked(dl) else curses.A_NORMAL
        dr_attr = curses.A_REVERSE | curses.A_BLINK if STOPS.sonar_blocked(dr) else curses.A_NORMAL
        
        stdscr.addstr(8, c3, "Sonar Obstacle:", curses.A_UNDERLINE)
        stdscr.addstr(9, c3, f"Left : {dl:.2f}m", dl_attr)
        stdscr.addstr(10, c3, f"Right: {dr:.2f}m", dr_attr)

        # --- LIDAR ---
        lf = node.lidar_data['front']
        lr = node.lidar_data['rear']
        ll = node.lidar_data['left']
        lright = node.lidar_data['right']
        front_clear = node.lidar_data['front_clear']
        rear_clear = node.lidar_data['rear_clear']
        
        # Highlight if blocked (not clear)
        lf_attr = curses.A_REVERSE | curses.A_BLINK if not front_clear else curses.A_NORMAL
        lr_attr = curses.A_REVERSE | curses.A_BLINK if not rear_clear else curses.A_NORMAL
        ll_attr = curses.A_NORMAL
        lright_attr = curses.A_NORMAL
        
        stdscr.addstr(12, c3, "LiDAR Obstacle:", curses.A_UNDERLINE)
        stdscr.addstr(13, c3, f"Front: {lf:.2f}m", lf_attr)
        stdscr.addstr(14, c3, f"Rear : {lr:.2f}m", lr_attr)
        stdscr.addstr(15, c3, f"Left : {ll:.2f}m", ll_attr)
        stdscr.addstr(16, c3, f"Right: {lright:.2f}m", lright_attr)

    # --- FOOTER ---
    stdscr.addstr(rows-1, 2, "Press 'Q' to Quit", curses.A_REVERSE)
    stdscr.refresh()

def curses_main(stdscr, node):
    curses.curs_set(0)
    stdscr.nodelay(True)

    # Screen refresh interval in seconds.
    # 100ms (10 Hz) gives responsive sensor updates without hammering the
    # terminal. The old 500ms felt sluggish because getch() blocked the
    # entire loop, starving spin_once of processing time.
    stdscr.timeout(100)

    while rclpy.ok():
        # ---------------------------------------------------------------
        # DRAIN ALL PENDING CALLBACKS (bounded)
        # ---------------------------------------------------------------
        # The dashboard subscribes to ~11 topics. Between redraws, dozens
        # of messages can queue up. spin_once() processes only ONE callback
        # per call. If we only call it once per loop, the display shows
        # stale data because the queue backs up.
        #
        # Fix: call spin_once up to 50 times per frame to drain the queue.
        # At 10 Hz refresh and ~11 topics publishing at 10-20 Hz each,
        # worst case is ~20 messages per 100ms frame. 50 gives headroom.
        # timeout_sec=0 means "process one pending callback, don't wait",
        # so this loop costs effectively nothing when the queue is empty.
        for _ in range(50):
            rclpy.spin_once(node, timeout_sec=0)

        draw_screen(stdscr, node)

        try:
            c = stdscr.getch()
            if c == ord('q') or c == ord('Q'):
                break
        except KeyboardInterrupt:
            break


def main(args=None):
    rclpy.init(args=args)
    node = UGVDashboard()
    try:
        curses.wrapper(curses_main, node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
