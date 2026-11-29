# Operator Laptop Setup (ROS 2 Jazzy in Distrobox)

The rover runs **ROS 2 Jazzy**. Mixing ROS distros across machines is not
supported, so a laptop on a newer Ubuntu (e.g. 26.04 with ROS 2 Lyrical) runs
Jazzy inside a [Distrobox](https://distrobox.it/) container. The box shares the
host's home directory, network and display, so RViz and DDS discovery work as
if Jazzy were installed natively.

## 1. Install Podman, Distrobox, and open the firewall

```bash
sudo apt install -y podman distrobox

# DDS discovery + data for domain 0, only from the local network
sudo ufw allow from 192.168.1.0/24 to any port 7400:7700 proto udp comment 'ROS 2 DDS (UGV02)'
```

Adjust the subnet to your LAN. Without this rule an active `ufw` silently
blocks all rover topics.

## 2. Create the Jazzy box

```bash
distrobox create --yes --name ugv-dev \
  --image docker.io/osrf/ros:jazzy-desktop-full \
  --additional-packages "ros-jazzy-imu-tools ros-jazzy-teleop-twist-keyboard python3-colcon-common-extensions"
distrobox enter ugv-dev -- true   # first entry runs the one-time init
```

## 3. Shell setup (`~/.bashrc`)

Because `$HOME` is shared between the host and the box, source whichever ROS
distro exists in the current environment instead of a hard-coded one:

```bash
if [ -f /opt/ros/jazzy/setup.bash ]; then          # inside ugv-dev
    source /opt/ros/jazzy/setup.bash
    UGV_WS="$HOME/Dev/UGV02/ugv_bot"                # path to this repo's ugv_bot/
    [ -f "$UGV_WS/install/setup.bash" ] && source "$UGV_WS/install/setup.bash"
    export QT_QPA_PLATFORM=xcb                      # RViz2 is happier on XWayland
    alias ugvrviz='rviz2 -d "$HOME/Dev/UGV02/laptop/ugv02.rviz"'
    alias ugvdrive='ros2 run ugv_bringup wasd_teleop'
    alias ugvbuild='(cd "$UGV_WS" && colcon build --symlink-install --packages-select ugv_bringup) && source "$UGV_WS/install/setup.bash"'
elif [ -f /opt/ros/lyrical/setup.bash ]; then      # host
    source /opt/ros/lyrical/setup.bash
fi
export ROS_DOMAIN_ID=0                              # rover uses the default domain
alias ugv='distrobox enter ugv-dev'
```

## 4. Build `ugv_bringup` on the laptop

Only `ugv_bringup` is needed on the laptop (for `wasd_teleop` etc.); the LiDAR
driver stays on the rover.

```bash
ugv            # enter the box
ugvbuild
```

## 5. Verify and use

With the rover's core launch running:

```bash
ros2 topic list          # expect /scan, /odom, /tf, /cmd_vel, /safety/*, ...
ros2 topic hz /scan      # ~10 Hz
ugvrviz                  # RViz with laptop/ugv02.rviz
ugvdrive                 # drive from the laptop (quit any teleop running on the rover first)
```

From the host without entering the box first:

```bash
distrobox enter ugv-dev -- bash -ic ugvrviz
distrobox enter ugv-dev -- bash -ic ugvdrive
```

## 6. Operator session (all windows in one command)

`laptop/ugvsession` runs pre-flight checks and then opens the full operator
workstation. Add `alias ugvsession="$HOME/Dev/UGV02/laptop/ugvsession"` on the
**host** (not inside the box) and run:

```bash
ugvsession              # SLAM + Nav2 session (ugv_slam_launch.py)
ugvsession core         # basic session (ugv_core_lidar.launch.py)
ugvsession stop         # stop the ROS launch on the rover
ugvsession status       # one-shot rover health
ugvsession check        # pre-flight only
ugvsession --help       # all options (--no-camera, --htop, --power-log, ...)
```

| Window | Runs on | What it is |
|---|---|---|
| UGV02 rover launch | rover container | `ros2 launch` output; Ctrl+C here stops all rover nodes |
| UGV02 rover health | rover host | `utilities/rover_health.sh` every 2 s: under-voltage/throttling, 5 V rail, temp, WiFi signal, clock sync, disk, running launch |
| UGV02 dashboard | rover container | `ugv_dashboard` curses telemetry (batteries, sensors, position) |
| UGV02 goals & missions | rover container | shell with a cheat sheet: Nav2 `send_goal`, `mission_executor`, lifecycle checks, `savemap` |
| UGV02 teleop (laptop) | laptop (`ugv-dev`) | `wasd_teleop`; keep it focused while driving |
| RViz | laptop (`ugv-dev`) | `laptop/ugv02_nav.rviz` (SLAM) or `laptop/ugv02.rviz` (core) |
| Camera | laptop browser | `http://ugv02.local:8889/cam` |
| htop / power log | rover host | only with `--htop` / `--power-log` |

If a launch is already running on the rover, the launch window follows its log
instead of starting a second one. To switch between SLAM and core, run
`ugvsession stop` first.

### RViz layouts

- **`ugv02_nav.rviz`** (SLAM + Nav2): fixed frame `map`, top-down view, SLAM
  map, global and local costmaps, robot model and footprint, LiDAR scan,
  global plan (green), Regulated Pure Pursuit collision arc and lookahead
  point. EKF odometry, TF and the SLAM pose graph are present but disabled.
  Send goals with the **2D Goal Pose** tool (publishes `/goal_pose`).
- **`ugv02.rviz`** (core): fixed frame `odom`, orbit view, robot model, TF,
  scan and wheel-odometry trail.

## Notes

- **RViz covariance:** `serial_bridge` publishes `1e6` variance for z/roll/pitch
  (meaning "ignore" to the EKF). RViz's Odometry display draws that literally as
  a kilometre-sized ellipsoid that tints the whole scene, so covariance drawing
  is disabled in `laptop/ugv02.rviz`.
- **Only one teleop at a time.** Two `/cmd_vel` publishers fight each other and
  cause jerky motion.
- **Time sync:** both machines should be NTP-synced (check with
  `chronyc tracking`); TF extrapolation errors in RViz usually mean clock skew.
