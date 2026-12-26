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

The URDF rotates the laser frame by 180 degrees for the rear-facing cable.

The IMU frame is rotated -90° (yaw = -π/2) because the BNO085's Y-axis 
points forward on the robot, but ROS expects X-axis forward.

USAGE:
------
  # Standard launch (LiDAR cable faces rear on robot)
  ros2 launch ugv_bringup ugv_core_lidar.launch.py

  # Set front/rear LiDAR and front sonar limits in config/rover_params.yaml.
  
  # Change IMU publish rate:
  ros2 launch ugv_bringup ugv_core_lidar.launch.py imu_rate:=100.0
"""

import os
from ugv_bringup.rover_config import ROVER_PARAMS
from launch import LaunchDescription
from ugv_bringup.profile_store import FOLDER, Library, launch_settings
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
        default_value=ROVER_PARAMS['sllidar_node']['ros__parameters']['serial_port'],
        description='Serial port for RPLidar C1'
    )
    
    # IMU publish rate
    imu_rate_arg = DeclareLaunchArgument(
        'imu_rate',
        default_value=str(ROVER_PARAMS['bno085_imu']['ros__parameters']['publish_rate']),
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
    rover_config = os.path.join(pkg_path, 'config', 'rover_params.yaml')
    bridge_params, _, profile_env = launch_settings(Library(FOLDER).selected())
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
            additional_env=profile_env,
            parameters=[rover_config, bridge_params, {'publish_tf': True}]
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
            parameters=[rover_config, {'serial_port': LaunchConfiguration('lidar_serial_port')}]
        ),
        
        # ---------------------------------------------------------------------
        # NODE 5: LASER SAFETY
        # 
        # Raw scan orientation and filtering come from rover_params.yaml.
        # ---------------------------------------------------------------------
        Node(
            package='ugv_bringup',
            executable='laser_safety',
            name='laser_safety',
            output='screen',
            parameters=[rover_config]
        ),
        
        # ---------------------------------------------------------------------
        # NODE 6: VIRTUAL BUMPER (Ultrasonic Backup)
        # 
        # The serial bridge requires both sonar ranges and the front
        # sonar flag. Rear clearance comes from LiDAR alone.
        # ---------------------------------------------------------------------
        Node(
            package='ugv_bringup',
            executable='virtual_bumper',
            name='virtual_bumper',
            output='screen',
            parameters=[rover_config]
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
            parameters=[rover_config, {'publish_rate': LaunchConfiguration('imu_rate')}]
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
