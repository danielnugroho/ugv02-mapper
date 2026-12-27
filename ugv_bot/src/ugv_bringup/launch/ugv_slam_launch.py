"""
ugv_slam_launch.py â€” UGV02 Geospatial Rover with SLAM

Launches all nodes for full SLAM operation: serial bridge, LiDAR, IMU,
EKF sensor fusion, and SLAM Toolbox scan matching.

SENSOR HIERARCHY (as tuned 14 February 2026):
===========================================
  PRIMARY:   SLAM (sync_slam_toolbox_node â€” scan matching for position)
  SECONDARY: EKF  (velocity-only odometry â€” smooth initial guess for SLAM)
  SUPPORT:   IMU  (gyro yaw rate only â€” magnetometer DISABLED)

DATA FLOW:
==========

  serial_bridge â”€â”€â–º /odom â”€â”€â”
  (wheel encoders)          â”‚
                            â”œâ”€â”€â–º EKF â”€â”€â–º odomâ†’base_link TF
  bno085_imu â”€â”€â–º /imu/data â”€â”˜   (velocity integrator)
  (gyro only)                          â”‚
                                       â–¼
  /scan -> slam_scan_filter -> /scan_slam -> SLAM Toolbox -> map to odom TF
  (RPLidar C1)                                    â”‚
                                                  â”œâ”€â”€â–º /map (occupancy grid)
                                                  â””â”€â”€â–º /slam_toolbox/graph_visualization

PARAMETER LOADING:
==================
  Hardware calibration parameters are loaded from rover_params.yaml for:
    - ugv_serial_bridge (dist_scale, wheel_base, heading correction, etc.)
    - bno085_imu (covariance values, publish rate, etc.)
    - virtual_bumper (stop distance, max range, etc.)
    - laser_safety (stop distance, zone width, etc.)
    - slam_scan_filter (near returns and antenna reflections for SLAM)

  The YAML uses node names as top-level keys. If a key doesn't match the
  node name in this launch file, parameters are SILENTLY IGNORED by ROS 2.
  See rover_params.yaml header for the authoritative key-to-node mapping.

  EKF and SLAM Toolbox have their own dedicated config files (ekf.yaml,
  slam_toolbox_online_sync.yaml) because they're complex third-party nodes
  with dozens of parameters that don't belong in the rover config.

STARTUP SEQUENCE:
=================
  t=0s:  serial_bridge, LiDAR, laser_safety, virtual_bumper, EKF start
  t=3s:  BNO085 IMU starts (delayed to avoid GPIO conflict with Blinka)
  t=5s:  SLAM Toolbox starts (delayed so EKF is publishing odomâ†’base_link)

LIFECYCLE NODE REQUIREMENT:
===========================
slam_toolbox is a ROS 2 LifecycleNode, NOT a regular Node. It starts in
"unconfigured" state and does NOTHING until explicitly transitioned:

  unconfigured â†’ [configure] â†’ inactive â†’ [activate] â†’ active

Only in "active" state does it subscribe to /scan_slam, look up TFs, and publish
/map. Using plain Node() leaves it stuck in "unconfigured" forever â€” no
errors, no output, just silence. This is the #1 silent failure mode.

The launch file automates this:
  1. LifecycleNode starts (unconfigured)
  2. EmitEvent sends TRANSITION_CONFIGURE
  3. Node loads params and sets up subscribers (inactive)
  4. OnStateTransition detects inactive â†’ sends TRANSITION_ACTIVATE
  5. Node transitions to active â†’ /map and mapâ†’odom TF appear

Author: Daniel Nugroho
Date: 21 February 2026
"""

import json
import os
from ugv_bringup.map_store import SELECTION, slam_settings
from ugv_bringup.rover_config import ROVER_PARAMS
from launch import LaunchDescription
from nav2_common.launch import RewrittenYaml
from ugv_bringup.profile_store import FOLDER, Library, launch_settings
from launch_ros.actions import Node, LifecycleNode
from launch.actions import (
    ExecuteProcess,
    DeclareLaunchArgument,
    TimerAction,
    EmitEvent,
    RegisterEventHandler,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from launch.events.matchers import matches_action
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from ament_index_python.packages import get_package_share_directory
from lifecycle_msgs.msg import Transition


def generate_launch_description():

    # =========================================================================
    # LAUNCH ARGUMENTS (overridable from command line)
    # =========================================================================
    # Only arguments for third-party nodes remain here.
    # All ugv_bringup node parameters are in rover_params.yaml.

    lidar_serial_port_arg = DeclareLaunchArgument(
        'lidar_serial_port',
        default_value=ROVER_PARAMS['sllidar_node']['ros__parameters']['serial_port'],
        description='Serial port for RPLidar C1'
    )

    # slam_toolbox >= 2.8.4 (Jazzy): when true, a scan is processed as soon as
    # EITHER minimum_travel_distance OR minimum_travel_heading is exceeded.
    # Fixes in-place turns not triggering map updates (slam_toolbox#807).
    # Ignored (unknown parameter) by older slam_toolbox versions.
    slam_precise_motion_check_arg = DeclareLaunchArgument(
        'slam_precise_motion_check',
        default_value='false',
        description='slam_toolbox check_min_dist_and_heading_precisely (true/false)'
    )

    # =========================================================================
    # PATHS
    # =========================================================================

    mediamtx_binary = '/root/mediamtx'
    mediamtx_config = '/root/mediamtx.yml'

    pkg_path = get_package_share_directory('ugv_bringup')
    urdf_file = os.path.join(pkg_path, 'urdf', 'ugv02.urdf')
    ekf_config = os.path.join(pkg_path, 'config', 'ekf.yaml')
    slam_config = os.path.join(pkg_path, 'config', 'slam_toolbox_online_sync.yaml')
    choice = json.loads(os.environ[SELECTION]) if SELECTION in os.environ else {'mode': 'new'}
    slam_executable, slam_params = slam_settings(choice)
    rover_config = os.path.join(pkg_path, 'config', 'rover_params.yaml')
    # Pin one version before any nodes start, including delayed Nav2 nodes.
    bridge_params, nav_params, profile_env = launch_settings(Library(FOLDER).selected())
    nav2_config = RewrittenYaml(
        source_file=os.path.join(pkg_path, 'config', 'nav2_params.yaml'),
        param_rewrites=nav_params, convert_types=True)

    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()

    # =========================================================================
    # SLAM TOOLBOX LIFECYCLE NODE
    # =========================================================================
    # Defined here (before LaunchDescription) so the lifecycle event
    # handlers below can reference it.

    slam_toolbox_node = LifecycleNode(
        package='slam_toolbox',
        executable=slam_executable,
        name='slam_toolbox',
        output='screen',
        namespace='',
        parameters=[
            slam_config,
            slam_params,
            {'use_sim_time': False},
            {'check_min_dist_and_heading_precisely': ParameterValue(
                LaunchConfiguration('slam_precise_motion_check'), value_type=bool)},
        ],
    )

    # When SLAM reaches "inactive" state â†’ automatically send "activate"
    activate_on_configure = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam_toolbox_node,
            goal_state='inactive',
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(slam_toolbox_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                ),
            ],
        )
    )

    # Trigger "configure" transition when the node starts
    configure_slam = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(slam_toolbox_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )

    # =========================================================================
    # LAUNCH DESCRIPTION
    # =========================================================================

    return LaunchDescription([

        # --- Launch arguments ---
        DeclareLaunchArgument(
            'drive_mode', default_value='ros', choices=['ros', 'manual', 'mission'],
            description='ROS or shared console with manual or mission control initially selected.'),
        lidar_serial_port_arg,
        slam_precise_motion_check_arg,

        # =================================================================
        # NODE 1: ROBOT STATE PUBLISHER
        # Reads URDF, publishes static TFs: base_linkâ†’laser, base_linkâ†’imu_link, etc.
        # =================================================================
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc}]
        ),

        # =================================================================
        # NODE 2: MEDIAMTX VIDEO STREAMER
        # Streams Global Shutter Camera via WebRTC for teleoperator feedback.
        # =================================================================
        ExecuteProcess(
            cmd=[mediamtx_binary, mediamtx_config],
            output='screen',
            name='mediamtx_service'
        ),

        # =================================================================
        # NODE 3: SERIAL BRIDGE (ESP32 â†” Pi 5)
        # Publishes /odom from wheel encoders, forwards /cmd_vel to motors.
        # Parameters loaded from rover_params.yaml [ugv_serial_bridge].
        # =================================================================
        Node(
            package='ugv_bringup',
            name='ugv_serial_bridge',
            executable='serial_bridge',
            output='screen',
            additional_env=profile_env,
            parameters=[rover_config, bridge_params, {'drive_mode': LaunchConfiguration('drive_mode')}],
        ),

        # =================================================================
        # NODE 4: RPLIDAR C1 DRIVER
        # Publishes /scan in 'laser' frame at ~10 Hz.
        # Port may be overridden from the launch command line.
        # =================================================================
        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            output='screen',
            parameters=[rover_config, {'serial_port': LaunchConfiguration('lidar_serial_port')}]
        ),

        # =================================================================
        # NODE 5: LASER SAFETY
        # Monitors /scan for obstacles, publishes safety flags.
        # Parameters loaded from rover_params.yaml [laser_safety].
        # =================================================================
        Node(
            package='ugv_bringup',
            executable='laser_safety',
            name='laser_safety',
            output='screen',
            parameters=[rover_config],
        ),

        # =================================================================
        # NODE 6: VIRTUAL BUMPER (Ultrasonic sensors)
        # MUST start BEFORE bno085_imu to claim GPIO pins first.
        # The Adafruit Blinka library (used by IMU) contaminates gpiozero
        # state if it initializes first.
        # Parameters loaded from rover_params.yaml [virtual_bumper].
        # =================================================================
        Node(
            package='ugv_bringup',
            executable='virtual_bumper',
            name='virtual_bumper',
            output='screen',
            parameters=[rover_config],
        ),

        # =================================================================
        # NODE 7: BNO085 IMU (delayed 3s â€” GPIO conflict avoidance)
        # Publishes /imu/data. EKF fuses only gyro yaw rate (vyaw).
        # Magnetometer heading is NOT fused (motor interference).
        # Parameters loaded from rover_params.yaml [bno085_imu].
        # =================================================================
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='ugv_bringup',
                    executable='bno085_imu',
                    name='bno085_imu',
                    output='screen',
                    parameters=[rover_config],
                ),
            ]
        ),

        # =================================================================
        # NODE 8: EKF (robot_localization)
        # Fuses: wheel odom vx + vyaw, IMU gyro vyaw
        # Publishes: odomâ†’base_link TF, /odometry/filtered
        # Does NOT fuse: positions or magnetometer (see ekf.yaml)
        # =================================================================
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config],
        ),

        # Leave raw /scan available to safety, Nav2 and the operator.
        Node(
            package='ugv_bringup',
            executable='slam_scan_filter',
            name='slam_scan_filter',
            output='screen',
            parameters=[rover_config],
        ),

        # =================================================================
        # NODE 9: SLAM TOOLBOX (delayed 5s â€” lifecycle node)
        # Subscribes: /scan_slam, odomâ†’base_link TF
        # Publishes:  mapâ†’odom TF, /map, /slam_toolbox/graph_visualization
        # =================================================================

        # Register lifecycle handler FIRST (must exist before node starts)
        activate_on_configure,

        # Start node + trigger configure after 5s delay
        TimerAction(
            period=5.0,
            actions=[
                slam_toolbox_node,
                configure_slam,
            ]
        ),

        # =================================================================
        # NODE 10: NAV2 NAVIGATION STACK (delayed 10s)
        # =================================================================
        # Nav2 requires SLAM to be active and publishing:
        #   - map->odom TF (for global position)
        #   - /map occupancy grid (for global costmap)
        #
        # The 10s delay ensures SLAM has had time to:
        #   1. Complete lifecycle transitions (configure -> activate)
        #   2. Process enough scans to build an initial map
        #   3. Publish a stable map->odom TF
        #
        # The Nav2 lifecycle_manager handles the internal startup of all
        # Nav2 nodes (controller_server, planner_server, behavior_server,
        # bt_navigator, waypoint_follower, velocity_smoother).
        # autostart=true in nav2_params.yaml means they automatically
        # transition through configure -> active.
        #
        # WHAT THIS STARTS:
        #   - controller_server: Drives the rover along planned paths
        #     (Regulated Pure Pursuit controller)
        #   - planner_server: Computes obstacle-free paths to goals
        #     (SmacPlanner2D)
        #   - behavior_server: Recovery behaviors when stuck
        #     (spin, backup, wait)
        #   - bt_navigator: Behavior tree that orchestrates navigation
        #   - waypoint_follower: Sequential multi-waypoint missions
        #   - velocity_smoother: DISABLED (serial_bridge handles rate limiting)
        #
        # DOES NOT START:
        #   - map_server: Not needed because SLAM publishes /map directly.
        #   - amcl: Not needed because SLAM provides localization.
        # =================================================================
        TimerAction(
            period=10.0,
            actions=[
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_navigation',
                    output='screen',
                    parameters=[nav2_config],
                ),
                Node(
                    package='nav2_controller',
                    executable='controller_server',
                    name='controller_server',
                    remappings=[('cmd_vel', 'drive/nav2')],
                    output='screen',
                    parameters=[nav2_config],
                ),
                Node(
                    package='nav2_planner',
                    executable='planner_server',
                    name='planner_server',
                    output='screen',
                    parameters=[nav2_config],
                ),
                Node(
                    package='nav2_behaviors',
                    executable='behavior_server',
                    name='behavior_server',
                    remappings=[('cmd_vel', 'drive/behavior')],
                    output='screen',
                    parameters=[nav2_config],
                ),
                Node(
                    package='nav2_bt_navigator',
                    executable='bt_navigator',
                    name='bt_navigator',
                    output='screen',
                    parameters=[nav2_config],
                ),
                Node(
                    package='nav2_waypoint_follower',
                    executable='waypoint_follower',
                    name='waypoint_follower',
                    output='screen',
                    parameters=[nav2_config],
                ),
                # VELOCITY SMOOTHER — DISABLED for now.
                # Your serial_bridge already does rate limiting via
                # ACCEL_LIMIT_LINEAR and ACCEL_LIMIT_ANGULAR constants.
                # Adding velocity_smoother creates topic routing complexity
                # (cmd_vel conflicts between Nav2, teleop, and serial_bridge).
                # Enable later if smoother Nav2 motion is needed.
                # See nav2_params.yaml for velocity_smoother configuration.
            ]
        ),
    ])
