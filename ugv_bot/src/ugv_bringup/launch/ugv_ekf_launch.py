"""
ugv_ekf_launch.py - UGV02 with Robot Localization EKF Sensor Fusion

This launch file integrates robot_localization's Extended Kalman Filter
to fuse wheel odometry with BNO085 IMU data for more accurate localization.

WHAT THIS DOES:
===============
1. Starts all the same nodes as ugv_core_lidar.launch.py
2. ADDS the robot_localization ekf_node
3. DISABLES TF publishing from serial_bridge (EKF takes over)

DATA FLOW:
==========
                    ┌─────────────────┐
                    │  serial_bridge  │
                    │  (wheel odom)   │
                    └────────┬────────┘
                             │ /odom
                             ▼
┌─────────────┐      ┌───────────────┐      ┌──────────────────┐
│ bno085_imu  │─────▶│   ekf_node    │─────▶│ /odometry/filtered│
│ (BNO085)    │      │ (robot_loc)   │      │ /tf (odom→base)   │
└─────────────┘      └───────────────┘      └──────────────────┘
    /imu/data              ▲
                           │
            ┌──────────────┴──────────────┐
            │ Fuses: position, velocity,  │
            │ orientation from both       │
            │ sensors using Kalman filter │
            └─────────────────────────────┘

BENEFITS OF EKF FUSION:
=======================
1. Yaw correction: IMU magnetometer corrects wheel odometry drift
2. Smooth motion: Kalman filter smooths out sensor noise
3. Redundancy: If one sensor fails, the other continues
4. Accurate velocities: Combined estimate is more reliable

STARTUP ORDER (CRITICAL):
=========================
Virtual Bumper (ultrasonics) MUST start BEFORE BNO085 IMU.
Adafruit Blinka (used by BNO085) contaminates the GPIO subsystem and
breaks gpiozero's pin access. The IMU is wrapped in a 3-second
TimerAction to give virtual_bumper time to claim its GPIO pins first.

If ultrasonics are stuck at 2.0m, increase the delay or investigate
pigpiod as an alternative GPIO backend.

USAGE:
======
  ros2 launch ugv_bringup ugv_ekf_launch.py

PREREQUISITES:
==============
  Install robot_localization in your Docker image:
  ros2 apt install ros-jazzy-robot-localization

Author: Daniel Nugroho
Date: February 2026
"""

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # =========================================================================
    # LAUNCH ARGUMENTS
    # =========================================================================
    
    lidar_serial_port_arg = DeclareLaunchArgument(
        'lidar_serial_port',
        default_value='/dev/ttyUSB0',
        description='Serial port for RPLidar C1'
    )
    
    lidar_angle_offset_arg = DeclareLaunchArgument(
        'lidar_angle_offset',
        default_value='0.0',
        description='Fine-tune angle offset in degrees'
    )
    
    stop_distance_arg = DeclareLaunchArgument(
        'stop_distance',
        default_value='0.35',
        description='Stop if obstacle closer than this (meters)'
    )
    
    imu_rate_arg = DeclareLaunchArgument(
        'imu_rate',
        default_value='50.0',
        description='IMU publish rate in Hz'
    )
    
    # =========================================================================
    # PATHS
    # =========================================================================
    
    mediamtx_binary = '/root/mediamtx'
    mediamtx_config = '/root/mediamtx.yml'
    
    pkg_path = get_package_share_directory('ugv_bringup')
    urdf_file = os.path.join(pkg_path, 'urdf', 'ugv02.urdf')
    ekf_config = os.path.join(pkg_path, 'config', 'ekf.yaml')
    
    # Read URDF content
    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()
    
    # =========================================================================
    # LAUNCH DESCRIPTION
    # =========================================================================
    
    return LaunchDescription([
        # ---------------------------------------------------------------------
        # LAUNCH ARGUMENTS
        # ---------------------------------------------------------------------
        lidar_serial_port_arg,
        lidar_angle_offset_arg,
        stop_distance_arg,
        imu_rate_arg,
        
        # ---------------------------------------------------------------------
        # NODE 1: ROBOT STATE PUBLISHER
        # Publishes URDF transforms (static frames)
        # ---------------------------------------------------------------------
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc}]
        ),
        
        # ---------------------------------------------------------------------
        # NODE 2: MEDIAMTX VIDEO STREAMER
        # ---------------------------------------------------------------------
        ExecuteProcess(
            cmd=[mediamtx_binary, mediamtx_config],
            output='screen',
            name='mediamtx_service'
        ),
        
        # ---------------------------------------------------------------------
        # NODE 3: SERIAL BRIDGE (ESP32 Communication)
        # 
        # CRITICAL CHANGE: publish_tf is now FALSE!
        # The EKF node will publish the odom→base_link transform instead.
        # This prevents two nodes from fighting over the same transform.
        # ---------------------------------------------------------------------
        Node(
            package='ugv_bringup',
            executable='serial_bridge',
            name='ugv_serial_bridge',
            output='screen',
            parameters=[
                {'serial_port': '/dev/ttyAMA0'},
                {'baud_rate': 115200},
                {'wheel_base': 0.175},
                {'dist_scale': 0.01003},
                {'publish_tf': False},     # <-- EKF handles TF now!
                {'publish_pose': True},    # <-- EKF needs pose data
            ]
        ),
        
        # ---------------------------------------------------------------------
        # NODE 4: RPLIDAR C1 DRIVER
        # ---------------------------------------------------------------------
        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            output='screen',
            parameters=[
                {'serial_port': LaunchConfiguration('lidar_serial_port')},
                {'serial_baudrate': 460800},
                {'frame_id': 'laser'},
                {'inverted': False},
                {'angle_compensate': True},
            ]
        ),
        
        # ---------------------------------------------------------------------
        # NODE 5: LASER SAFETY
        # ---------------------------------------------------------------------
        Node(
            package='ugv_bringup',
            executable='laser_safety',
            name='laser_safety',
            output='screen',
            parameters=[
                {'stop_distance': LaunchConfiguration('stop_distance')},
                {'warn_distance': 0.60},
                {'angle_offset': LaunchConfiguration('lidar_angle_offset')},
                {'front_min_angle': -30.0},
                {'front_max_angle': 30.0},
                {'rear_min_angle': 150.0},
                {'rear_max_angle': 210.0},
            ]
        ),
        
        # ---------------------------------------------------------------------
        # NODE 6: VIRTUAL BUMPER (Ultrasonic Backup)
        #
        # CRITICAL: Must start BEFORE bno085_imu!
        # Blinka (used by BNO085) contaminates GPIO state and breaks
        # gpiozero. By starting virtual_bumper first, gpiozero claims
        # the GPIO pins before Blinka can interfere.
        #
        # The companion fix is in virtual_bumper.py itself, which sets
        # LGPIOFactory explicitly before importing DistanceSensor.
        # Both fixes are required — one without the other is not enough.
        # ---------------------------------------------------------------------
        Node(
            package='ugv_bringup',
            executable='virtual_bumper',
            name='virtual_bumper',
            output='screen',
            parameters=[
                {'stop_distance': 0.30},
                {'max_range': 2.0},
                {'publish_rate': 10.0},
            ]
        ),
        
        # ---------------------------------------------------------------------
        # NODE 7: BNO085 IMU (DELAYED START — 3 SECONDS)
        #
        # CRITICAL: Wrapped in TimerAction to delay startup by 3 seconds.
        # This gives virtual_bumper time to fully initialize gpiozero and
        # claim GPIO pins before Blinka loads via `import board`.
        #
        # If ultrasonics are still stuck at 2.0m after this fix:
        #   1. Try increasing the delay from 3.0 to 5.0 seconds
        #   2. Install pigpiod on the host for more robust GPIO isolation
        #
        # DO NOT remove this TimerAction without understanding the GPIO
        # conflict — see virtual_bumper.py header for full explanation.
        # ---------------------------------------------------------------------
        TimerAction(
            period=3.0,  # Wait 3 seconds for virtual_bumper to claim GPIO
            actions=[
                Node(
                    package='ugv_bringup',
                    executable='bno085_imu',
                    name='bno085_imu',
                    output='screen',
                    parameters=[
                        {'i2c_address': 0x4A},
                        {'publish_rate': LaunchConfiguration('imu_rate')},
                        {'frame_id': 'imu_link'},
                        {'publish_mag': True},
                        # Covariance parameters (tune based on your environment)
                        {'orientation_variance': 0.003},       # ~3° accuracy
                        {'angular_velocity_variance': 0.0004}, # ~1°/s accuracy
                        {'linear_acceleration_variance': 0.01},
                    ]
                ),
            ]
        ),
        
        # ---------------------------------------------------------------------
        # NODE 8: ROBOT LOCALIZATION EKF
        # 
        # Subscribes to:
        #   - /odom (wheel odometry from serial_bridge)
        #   - /imu/data (BNO085 IMU)
        # 
        # Publishes:
        #   - /odometry/filtered (fused odometry estimate)
        #   - /tf (odom → base_link transform)
        # 
        # The EKF combines wheel odometry (good for position) with IMU
        # (good for orientation) to produce a better estimate than either
        # sensor alone.
        # ---------------------------------------------------------------------
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config],
        ),
    ])
