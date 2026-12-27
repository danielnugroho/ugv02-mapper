# Operator workstation setup

[Documentation index](README.md) · [Python console](#python-console-on-the-host) · [Terminal tools](#compatibility-and-terminal-tools) · [Update](#7-updating-the-workstation-repo)

For the Python console, complete [repository and SSH access](#0-repository-and-ssh-access)
and [host setup](#python-console-on-the-host). Use the launcher from the
checkout or set the alias in §6. Simulation works offline. The live console
uses SSH and the Pi's video stream. No local ROS environment or DDS firewall
rule is needed for this path.

Sections 1–5 add the optional terminal environment on a Linux workstation.
The project uses matching ROS 2 Jazzy in [Distrobox](https://distrobox.it/)
for RViz and keyboard teleop. The original host checks used Ubuntu 26.04.
The box shares the user's home, network and display.

## 0. Repository and SSH access

These examples use `~/Dev/UGV02`. Adjust the path if necessary.

```bash
sudo apt install -y git openssh-client
mkdir -p ~/Dev
git clone https://github.com/danielnugroho/ugv02-mapper.git ~/Dev/UGV02
cd ~/Dev/UGV02
```

For live use check the Pi host key. Use an existing SSH identity or create
one if needed. Set `UGV_USER` to the Pi login if it differs from the local
username. The host defaults to `ugv02.local`. Keep these exports in the
launching shell.

```bash
export UGV_HOST=ugv02.local
export UGV_USER="$USER"   # replace with the Pi login if different
[ -f ~/.ssh/id_ed25519 ] || ssh-keygen -t ed25519
ssh-copy-id "$UGV_USER@$UGV_HOST"
ssh -o BatchMode=yes "$UGV_USER@$UGV_HOST" hostname
```

Verify passwordless access and Docker permissions on the Pi. For the
GUI, continue at [host setup](#python-console-on-the-host).

## 1. Install Podman, Distrobox, and open the firewall

```bash
sudo apt install -y podman distrobox

# DDS discovery + data for domain 0, only from the local network
sudo ufw allow from 192.168.1.0/24 to any port 7400:7700 proto udp comment 'ROS 2 DDS (UGV02)'
```

The subnet above is an example. Check the trusted LAN and existing firewall
policy before applying a rule. An active firewall can block DDS discovery
or data. Limit any exception to the intended network.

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
    alias ugvrviz='rviz2 -d "$HOME/Dev/UGV02/laptop/ugv02.rviz"'          # core layout
    alias ugvrviznav='rviz2 -d "$HOME/Dev/UGV02/laptop/ugv02_nav.rviz"'   # SLAM/Nav2 layout
    alias ugvdrive='ros2 run ugv_bringup wasd_teleop'
    alias ugvbuild='(cd "$UGV_WS" && colcon build --symlink-install --packages-select ugv_bringup) && source "$UGV_WS/install/setup.bash"'
elif [ -f /opt/ros/lyrical/setup.bash ]; then      # host with a newer native ROS (optional)
    source /opt/ros/lyrical/setup.bash
fi
export ROS_DOMAIN_ID=0                              # rover uses the default domain
alias ugv='distrobox enter ugv-dev'
alias ugvsession="$HOME/Dev/UGV02/laptop/ugvsession"   # operator launcher on the host
```

- Remove any existing unconditional `source /opt/ros/<distro>/setup.bash`
  line from `~/.bashrc` first — inside the box it would load the wrong distro
  (or fail).
- On a host without native ROS the `elif` branch simply does nothing. On an
  Ubuntu 24.04 host with native Jazzy, the first branch applies on the host
  too, which is fine (same distro as the rover).
- Open a new terminal (or `source ~/.bashrc`) after editing.

## 4. Build `ugv_bringup` on the laptop

Only `ugv_bringup` is needed on the laptop (for `wasd_teleop` etc.); the LiDAR
driver stays on the rover.

```bash
ugv            # enter the box
ugvbuild
```

## 5. Verify and use

With the rover's core launch running, check discovery from inside the box.
Use the [terminal controls](operations.md#terminal-controls) only when the
operator is ready and no other velocity source is active.

```bash
echo "$ROS_DISTRO"       # expect jazzy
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

## 6. Operator session

Run the launcher on the **workstation host**. If it is missing from your path,
set `alias ugvsession="$HOME/Dev/UGV02/laptop/ugvsession"` with the path to
your checkout. The alias follows launcher updates when you pull the repository.

Use the [daily commands](operator_console.md#start-a-session) for simulation,
driving and viewing. [Operations](operations.md#standard-terminal-session)
covers the optional terminal windows, pre-flight and launch changes.

### Compatibility and terminal tools

Older launch commands still work. If you use a local SSH-agent wrapper, include
`drive` and `live` alongside their older spellings when unlocking the key.
The simulator needs no SSH key.

| Earlier command | Behaviour |
|---|---|
| `ugvsession gui` or `ugvsession gui sim` | Same as `ugvsession sim` |
| `ugvsession gui drive` | Same as `ugvsession drive` |
| `ugvsession gui live` | Same as `ugvsession live` |
| `ugvsession gui missions` | Open the offline editor directly |
| `ugvsession gui missions --live` | Open the shared console on Missions. A new launch starts in mission mode. |
| `ugvsession check` | Run pre-flight separately. It can start the container and clean up stale camera processes. |

### Python console on the host

The [operator console](operator_console.md) runs on the
workstation host with Python 3.10+, PyQt6 and PyYAML. From the repository root
on Ubuntu, install the dependencies and open the offline simulator.
If your Python already has the packages listed in
[requirements.txt](../laptop/ugv02-console/requirements.txt), you can
skip the virtual environment and pip steps.

```bash
sudo apt install python3-venv openssh-client ffmpeg python3-gi gir1.2-gstreamer-1.0 \
    gstreamer1.0-plugins-base gstreamer1.0-plugins-good gstreamer1.0-libav
cd laptop/ugv02-console
python3 -m venv --system-site-packages ~/.venvs/ugv02-console
source ~/.venvs/ugv02-console/bin/activate
python3 -m pip install -r requirements.txt
python3 console.py
```

In a new terminal, activate the same environment before launching.
The initial **Drive** screen uses simulated data. Close it before
opening another mode. For a live connection, check the SSH login in §0
and run these checks from `laptop/ugv02-console`.

```bash
python3 -c 'from video_sources import gstreamer; g = gstreamer(); print(g.version_string() if g else "FFmpeg fallback")'
ffmpeg -version
../ugvsession status
```

For shared manual control, missions and Explore (protocol 4), [update the Pi checkout and rebuild](operations.md#7-updating-the-rover-software) before using the matching console. The [installed controller](drive_controller.md) owns all motor commands. The GUI reads telemetry and sends manual input over SSH.

GStreamer 1.22+ needs the system GI bindings to measure sender timing.
An isolated environment can use FFmpeg with H.264 decoding and `-fps_mode`
for local frame age only. Compare the [decoder options](../laptop/ugv02-console/README.md#camera-delay)
and [check camera delay while parked](operator_console.md#check-camera-delay-while-parked).

If the key is locked, unlock it in the same terminal's SSH agent. The GUI
uses ROS on the Pi. A missing Distrobox warning concerns terminal teleop and
RViz. Follow the [first drive checks](operator_console.md#first-manual-drive)
before enabling motion. From this directory, use `../ugvsession` if the
[host alias](#6-operator-session) is unavailable.

### RViz layouts

- **`ugv02_nav.rviz`** (SLAM + Nav2): fixed frame `map`, top-down view, SLAM
  map, global and local costmaps, robot model and footprint, LiDAR scan,
  global plan (green), Regulated Pure Pursuit collision arc and lookahead
  point. EKF odometry, TF and the SLAM pose graph are present but disabled.
  Send goals with the **2D Goal Pose** tool (publishes `/goal_pose`).
- **`ugv02.rviz`** (core): fixed frame `odom`, orbit view, robot model, TF,
  scan and wheel-odometry trail.

## 7. Updating the workstation repo

Each operator computer has its own clone, and `ugvsession`, the RViz layouts
and `wasd_teleop` all run from it. After changes are pushed from another
computer, bring this one up to date on the **host** (not inside the box):

```bash
cd ~/Dev/UGV02
git status              # expect "working tree clean"
git pull --ff-only      # move forward to match GitHub
git log --oneline -1    # should match the newest commit on GitHub
```

- If fast-forward fails, inspect local commits and resolve the divergence
  with the maintainer before publishing changes.
- Preserve local changes before updating. Resolve any conflicts and check
  the resulting revision before using `ugvsession`.

  | Changed | Action |
  |---|---|
  | `laptop/ugv02-console/` | Park before reopening. Update dependencies if `requirements.txt` changed. A [bundled app](../laptop/ugv02-console/README.md#build-the-single-file-app) needs rebuilding. |
  | `laptop/ugvsession`, RViz layouts, `docs/` | Use directly from the clone |
  | `ugv_bot/src/ugv_bringup/` | `ugv` then `ugvbuild` (rebuilds `wasd_teleop` etc. in the box) |
  | This guide's `~/.bashrc` block (§3) | Copy the changes into `~/.bashrc`, open a new terminal |

The workstation pull does **not** update the rover; that has its own pull and
rebuild ([operations.md § Updating the rover software](operations.md#7-updating-the-rover-software)).

Pushing from this computer needs a GitHub login once:
`sudo apt install -y gh`, `gh auth login --hostname github.com --git-protocol https --web`,
`gh auth setup-git`.

## Notes

- **RViz covariance:** `serial_bridge` publishes `1e6` variance for z/roll/pitch
  (meaning "ignore" to the EKF). RViz's Odometry display draws that literally as
  a kilometre-sized ellipsoid that tints the whole scene, so covariance drawing
  is disabled in `laptop/ugv02.rviz`.
- **Only one teleop at a time.** Competing velocity publishers now inhibit motion on the Pi.
- **Time sync:** both machines should be NTP-synced (check with
  `chronyc tracking`); TF extrapolation errors in RViz usually mean clock skew.
