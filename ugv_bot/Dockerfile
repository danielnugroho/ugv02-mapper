# =============================================================================
# =============================================================================
# UGV02 GEOSPATIAL ROVER - DOCKERFILE (with SLAM Toolbox)
# =============================================================================
# This Dockerfile creates a fully self-contained ROS 2 Jazzy environment with:
#   - All system dependencies pre-installed
#   - sllidar_ros2 driver pre-compiled (for RPLidar C1)
#   - SLAM Toolbox for mapping and localization
#   - Ready to run without manual setup steps
#
# Build with:    docker compose build --no-cache
# Or manually:   docker build -t ugv_bot:latest .
#
# CHANGELOG:
#   - 21 February 2026: Added ros-jazzy-slam-toolbox and ros-jazzy-nav2-map-server
#                     for SLAM mapping and map saving capabilities.
#   - 21 February 2026: Added ros-jazzy-navigation2 and ros-jazzy-nav2-bringup
#                     for full Nav2 autonomous navigation (path planning,
#                     obstacle avoidance, waypoint following).
#                     Adds ~1.5-2 GB to image. Ensure 6+ GB free disk space.
#   - 29 November 2026: Rebuilt with current Jazzy packages (slam_toolbox
#                     2.8.5, navigation2 1.3.14, robot_localization 3.8.4).
#                     Adafruit pip packages pinned to the Feb 2026 set.
#
# Last updated: 29 November 2026
# =============================================================================

FROM ros:jazzy-ros-base

# Prevent interactive prompts during package installation
ENV DEBIAN_FRONTEND=noninteractive

# =============================================================================
# STAGE 1: Install System Dependencies
# =============================================================================
# Packages grouped by purpose for clarity:
#
# PYTHON TOOLS:
#   python3-pip         - Package installer (for any future pip needs)
#   python3-serial      - CRITICAL: Serial communication with ESP32
#
# RASPBERRY PI HARDWARE:
#   python3-gpiozero    - GPIO control library
#   python3-rpi-lgpio   - Low-level GPIO (required by gpiozero on Pi 5)
#   python3-smbus       - I2C communication (for INA219 battery monitor)
#
# BUILD TOOLS (for compiling sllidar_ros2):
#   build-essential     - gcc, g++, make
#   cmake               - Build system
#   git                 - Clone repositories
#
# ROS 2 PACKAGES:
#   ros-jazzy-tf2-ros           - TF2 transforms (for laser frame)
#   ros-jazzy-robot-localization - EKF sensor fusion
#   ros-jazzy-slam-toolbox      - SLAM for mapping and localization (NEW!)
#   ros-jazzy-nav2-map-server   - Map saving utility (NEW!)
#   ros-jazzy-navigation2       - Full Nav2 autonomous navigation stack
#                                 Includes: controller, planner, costmap,
#                                 behavior tree navigator, lifecycle manager,
#                                 waypoint follower, behaviors (spin/backup/wait).
#                                 nav2-map-server is a subset of this package.
#
# UTILITIES:
#   nano                - Text editor
#   iputils-ping        - Network diagnostics
#
# =============================================================================

RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-serial \
    python3-gpiozero \
    python3-rpi-lgpio \
    python3-smbus \
    build-essential \
    cmake \
    git \
    ros-jazzy-tf2-ros \
    nano \
    iputils-ping \
    ros-jazzy-robot-localization \
    ros-jazzy-slam-toolbox \
    ros-jazzy-nav2-map-server \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup \
    && rm -rf /var/lib/apt/lists/*

# =============================================================================
# STAGE 2: Set Up ROS 2 Workspace
# =============================================================================

WORKDIR /root/ros2_ws

# Create the src directory structure and maps directory for SLAM output
RUN mkdir -p /root/ros2_ws/src \
    && mkdir -p /root/ros2_ws/maps

# =============================================================================
# STAGE 3: Install Python Libraries for Sensors
# =============================================================================
# The BNO085 IMU requires the Adafruit CircuitPython library.
# We install it here so it's available when the container starts.
#
# VERSIONS ARE PINNED (Nov 2026). An unpinned rebuild pulled Adafruit-Blinka
# 10.x, which switched the Pi 5 backend to `gpiod` (not installed) and broke
# bno085_imu at import. Blinka also interacts with gpiozero (see the
# Blinka-vs-gpiozero lesson in docs/system_documentation.md), so only change
# these together with a full sensor test. Known-good set from Feb 2026:
# =============================================================================

RUN pip install --break-system-packages \
    "adafruit-circuitpython-bno08x==1.3.1" \
    "Adafruit-Blinka==8.69.0" \
    "Adafruit-PlatformDetect==3.87.0" \
    "adafruit-circuitpython-busdevice==5.2.15" \
    "adafruit-circuitpython-typing==1.12.3" \
    "Adafruit-PureIO==1.1.11"

# =============================================================================
# STAGE 4: Clone and Build sllidar_ros2 Driver
# =============================================================================
# The RPLidar C1 requires the sllidar_ros2 driver from Slamtec.
# We clone it from GitHub and build it during the Docker image creation.
# This way, the driver is ready to use immediately when the container starts.
#
# Repository: https://github.com/Slamtec/sllidar_ros2
# RPLidar C1 specifications:
#   - Baud rate: 460800
#   - Range: 0.05m - 12m
#   - Scan rate: ~10 Hz
# =============================================================================

# Clone the sllidar_ros2 package into the workspace
RUN cd /root/ros2_ws/src && \
    git clone https://github.com/Slamtec/sllidar_ros2.git

# Build the sllidar_ros2 package
# We source the ROS setup first, then run colcon build
RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && \
    cd /root/ros2_ws && \
    colcon build --packages-select sllidar_ros2"

# =============================================================================
# STAGE 5: Configure Shell Environment
# =============================================================================
# Add automatic sourcing of ROS 2 and the workspace to .bashrc
# This means you don't have to manually source these files every time
# you enter the container.
# =============================================================================

RUN echo "" >> /root/.bashrc && \
    echo "# ==============================================" >> /root/.bashrc && \
    echo "# AUTO-SOURCE ROS 2 AND WORKSPACE" >> /root/.bashrc && \
    echo "# ==============================================" >> /root/.bashrc && \
    echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc && \
    echo "if [ -f /root/ros2_ws/install/setup.bash ]; then" >> /root/.bashrc && \
    echo "    source /root/ros2_ws/install/setup.bash" >> /root/.bashrc && \
    echo "fi" >> /root/.bashrc && \
    echo "" >> /root/.bashrc && \
    echo "# Helpful aliases" >> /root/.bashrc && \
    echo "alias rebuild='cd /root/ros2_ws && colcon build && source install/setup.bash'" >> /root/.bashrc && \
    echo "alias cb='colcon build'" >> /root/.bashrc && \
    echo "alias cbs='colcon build && source install/setup.bash'" >> /root/.bashrc && \
    echo "" >> /root/.bashrc && \
    echo "# ==============================================" >> /root/.bashrc && \
    echo "# SLAM MAP SAVING ALIASES" >> /root/.bashrc && \
    echo "# ==============================================" >> /root/.bashrc && \
    echo "alias savemap='ros2 run nav2_map_server map_saver_cli -f /root/ros2_ws/maps/ugv02_map'" >> /root/.bashrc && \
    echo "alias savegraph='ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \"{filename: /root/ros2_ws/maps/ugv02_graph}\"'" >> /root/.bashrc && \
    echo "" >> /root/.bashrc && \
    echo "# ==============================================" >> /root/.bashrc && \
    echo "# PIWAKE - RTC Wake Alarm for Raspberry Pi 5" >> /root/.bashrc && \
    echo "# ==============================================" >> /root/.bashrc && \
    echo "# Usage: piwake <seconds>" >> /root/.bashrc && \
    echo "# Sets a wake alarm and shuts down. Pi will auto-boot after <seconds>." >> /root/.bashrc && \
    echo "# Useful for scheduled autonomous missions or power saving." >> /root/.bashrc && \
    echo "# ==============================================" >> /root/.bashrc && \
    echo "piwake() {" >> /root/.bashrc && \
    echo "  if [ -z \"\$1\" ]; then" >> /root/.bashrc && \
    echo "    echo \"Usage: piwake <seconds>\"" >> /root/.bashrc && \
    echo "    return 1" >> /root/.bashrc && \
    echo "  fi" >> /root/.bashrc && \
    echo "  echo \"Setting wake alarm for \$1 seconds...\"" >> /root/.bashrc && \
    echo "  echo 0 | sudo tee /sys/class/rtc/rtc0/wakealarm > /dev/null" >> /root/.bashrc && \
    echo "  echo \"+\$1\" | sudo tee /sys/class/rtc/rtc0/wakealarm > /dev/null" >> /root/.bashrc && \
    echo "  echo \"Shutting down...\"" >> /root/.bashrc && \
    echo "  sudo poweroff" >> /root/.bashrc && \
    echo "}" >> /root/.bashrc

# =============================================================================
# FINAL: Set Working Directory
# =============================================================================

WORKDIR /root/ros2_ws
