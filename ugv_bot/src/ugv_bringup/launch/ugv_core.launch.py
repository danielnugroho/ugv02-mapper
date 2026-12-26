"""
ugv_core_lidar.launch.py - UGV02 Core Launch with LiDAR Support

This launch file starts:
1. robot_state_publisher - Publishes URDF transforms (including laser frame!)
2. MediaMTX             - Video streaming server
3. ugv_serial_bridge    - ESP32 communication + odometry
4. sllidar_ros2         - RPLidar C1 driver
5. laser_safety         - LiDAR-based obstacle detection
6. virtual_bumper       - Ultrasonic backup (close-range safety)

COORDINATE FRAME NOTES:
-----------------------
The laser frame transform is now defined in the URDF (ugv02.urdf), NOT as a 
static transform in this launch file. This is cleaner and keeps all frame
definitions in one place.

The URDF rotates the laser frame by 180 degrees for the rear-facing cable.

USAGE:
------
  # Standard launch (LiDAR cable faces rear on robot)
  ros2 launch ugv_bringup ugv_core_lidar.launch.py

  # Set front/rear LiDAR and front sonar limits in config/rover_params.yaml.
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
        
        # ---------------------------------------------------------------------
        # NODE 1: ROBOT STATE PUBLISHER
        # 
        # Reads the URDF and publishes transforms for all links, including:
        # - base_link → brain_link
        # - base_link → camera_link  
        # - base_link → sonar_left_link
        # - base_link → sonar_right_link
        # - base_link → laser  ← This is where the 180° rotation happens!
        # 
        # The laser frame in URDF has rpy="0 0 3.14159" which rotates it 180°.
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
        # NOTE: Static transform publisher REMOVED
        # 
        # We previously had a static_transform_publisher here for base_link→laser.
        # This is now handled by the URDF via robot_state_publisher.
        # 
        # Benefits of URDF approach:
        # - All frame definitions in one file
        # - Easier to visualize in RViz
        # - Can add collision geometry later for Nav2
        # - Follows ROS best practices
        # ---------------------------------------------------------------------
    ])
