"""
ugv_core_lidar.launch.py - UGV02 Core Launch with LiDAR Support

This launch file starts:
1. robot_state_publisher - Publishes URDF transforms (including laser frame!)
2. MediaMTX             - Video streaming server
3. ugv_serial_bridge    - ESP32 communication + odometry
4. sllidar_ros2         - RPLidar C1 driver
5. laser_safety         - LiDAR-based obstacle detection
6. virtual_bumper       - Ultrasonic backup (close-range safety)
7. bno085_imu           - BNO085 9-DOF IMU driver

COORDINATE FRAME NOTES:
-----------------------
The laser frame transform is now defined in the URDF (ugv02.urdf), NOT as a 
static transform in this launch file. This is cleaner and keeps all frame
definitions in one place.

The URDF has the laser frame rotated 180° (yaw = π) because the LiDAR's
cable faces forward on the robot, but the LiDAR's 0° points away from cable.

The IMU frame is rotated -90° (yaw = -π/2) because the BNO085's Y-axis 
points forward on the robot, but ROS expects X-axis forward.

USAGE:
------
  # Standard launch (LiDAR cable faces forward on robot)
  ros2 launch ugv_bringup ugv_core_lidar.launch.py

  # If you need to fine-tune the angle offset in software:
  ros2 launch ugv_bringup ugv_core_lidar.launch.py lidar_angle_offset:=5.0
  
  # Change stop distance:
  ros2 launch ugv_bringup ugv_core_lidar.launch.py stop_distance:=0.40
  
  # Change IMU publish rate:
  ros2 launch ugv_bringup ugv_core_lidar.launch.py imu_rate:=100.0
"""

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # =========================================================================
    # LAUNCH ARGUMENTS
    # These can be overridden from the command line
    # =========================================================================
    
    # LiDAR serial port
    lidar_serial_port_arg = DeclareLaunchArgument(
        'lidar_serial_port',
        default_value='/dev/ttyUSB0',
        description='Serial port for RPLidar C1'
    )
    
    # Software angle offset for fine-tuning
    # The main 180Â° rotation is in the URDF, this is for small adjustments
    lidar_angle_offset_arg = DeclareLaunchArgument(
        'lidar_angle_offset',
        default_value='0.0',
        description='Fine-tune angle offset in degrees (after URDF transform)'
    )
    
    # Safety stop distance
    stop_distance_arg = DeclareLaunchArgument(
        'stop_distance',
        default_value='0.35',
        description='Stop if obstacle closer than this (meters)'
    )
    
    # IMU publish rate
    imu_rate_arg = DeclareLaunchArgument(
        'imu_rate',
        default_value='50.0',
        description='IMU publish rate in Hz (default 50, max ~400)'
    )
    
    # =========================================================================
    # PATHS
    # =========================================================================
    
    # MediaMTX paths
    mediamtx_binary = '/root/mediamtx'
    mediamtx_config = '/root/mediamtx.yml'
    
    # URDF path
    pkg_path = get_package_share_directory('ugv_bringup')
    urdf_file = os.path.join(pkg_path, 'urdf', 'ugv02.urdf')
    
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
        # 
        # Reads the URDF and publishes transforms for all links, including:
        # - base_link â†’ brain_link
        # - base_link â†’ camera_link  
        # - base_link â†’ sonar_left_link
        # - base_link â†’ sonar_right_link
        # - base_link â†’ laser  â† This is where the 180Â° rotation happens!
        # 
        # The laser frame in URDF has rpy="0 0 3.14159" which rotates it 180Â°.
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
                {'dist_scale': 0.010}
            ]
        ),
        
        # ---------------------------------------------------------------------
        # NODE 4: RPLIDAR C1 DRIVER
        # 
        # Publishes: /scan (sensor_msgs/LaserScan)
        # 
        # IMPORTANT: frame_id must be "laser" to match the URDF link name!
        # The URDF handles the coordinate transform, so the driver just
        # publishes raw data in the "laser" frame.
        # ---------------------------------------------------------------------
        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            output='screen',
            parameters=[
                {'serial_port': LaunchConfiguration('lidar_serial_port')},
                {'serial_baudrate': 460800},      # C1 uses 460800 baud
                {'frame_id': 'laser'},            # Must match URDF link name!
                {'inverted': False},              # True if mounted upside-down
                {'angle_compensate': True},       # Improves angular accuracy
            ]
        ),
        
        # ---------------------------------------------------------------------
        # NODE 5: LASER SAFETY
        # 
        # Converts /scan data into safety flags.
        # 
        # Since the URDF already rotates the laser frame 180Â°, the scan data
        # is now in the correct orientation (0Â° = robot forward).
        # 
        # The angle_offset parameter here is for FINE-TUNING only.
        # If your front detection is slightly off, adjust it here.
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
        # Keeps the ultrasonics running as a backup safety layer.
        # Useful for:
        # - Close-range detection (<5cm, where LiDAR has blind spot)
        # - Redundancy if LiDAR fails
        # 
        # Both laser_safety and virtual_bumper publish to:
        #   /safety/front_clear
        #   /safety/rear_clear
        # 
        # The serial_bridge subscribes to these and will stop if EITHER
        # reports an obstacle.
        # 
        # To disable ultrasonics, comment out this entire Node block.
        # ---------------------------------------------------------------------
        Node(
            package='ugv_bringup',
            executable='virtual_bumper',
            name='virtual_bumper',
            output='screen'
        ),
        
        # ---------------------------------------------------------------------
        # NODE 7: BNO085 IMU
        # 
        # Publishes orientation, angular velocity, and linear acceleration
        # from the Adafruit BNO085 9-DOF IMU.
        # 
        # Topics published:
        #   /imu/data (sensor_msgs/Imu) - orientation, gyro, accel
        #   /imu/mag  (sensor_msgs/MagneticField) - magnetometer
        # 
        # The IMU frame transform (base_link -> imu_link) is defined in the URDF
        # with a -90 deg yaw rotation to align BNO085 Y-forward with ROS X-forward.
        # ---------------------------------------------------------------------
        Node(
            package='ugv_bringup',
            executable='bno085_imu',
            name='bno085_imu',
            output='screen',
            parameters=[
                {'i2c_address': 0x4A},           # Default BNO085 address
                {'publish_rate': LaunchConfiguration('imu_rate')},
                {'frame_id': 'imu_link'},        # Must match URDF link name!
                {'publish_mag': True},           # Also publish magnetometer data
            ]
        ),
        
        # ---------------------------------------------------------------------
        # NOTE: Static transform publisher REMOVED
        # 
        # All frame definitions (laser, imu_link, etc.) are now in the URDF
        # and published by robot_state_publisher.
        # 
        # Benefits of URDF approach:
        # - All frame definitions in one file
        # - Easier to visualize in RViz
        # - Can add collision geometry later for Nav2
        # - Follows ROS best practices
        # ---------------------------------------------------------------------
    ])
