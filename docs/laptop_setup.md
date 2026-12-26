# Operator Workstation Setup (ROS 2 Jazzy in Distrobox)

Use this for **any** computer that should operate the rover (laptop,
desktop). Tested on Ubuntu 26.04 (Nov 2026); the same steps apply to 24.04.
About 15 minutes, most of it downloading the ~4 GB container image.

For the **[Python operator console](#python-console-on-the-host)**, start with
the repository in §0. The simulator works offline. Live use needs SSH access
to the rover. Only the terminal teleop and RViz workflow needs the local
ROS environment in §§1–5.

The rover runs **ROS 2 Jazzy**. Mixing ROS distros across machines is not
supported, so a workstation on a newer Ubuntu (e.g. 26.04 with ROS 2 Lyrical)
runs Jazzy inside a [Distrobox](https://distrobox.it/) container. Even on
Ubuntu 24.04 (where Jazzy installs natively) the distrobox keeps every
workstation identical and is what `ugvsession` expects. The box shares the
host's home directory, network and display, so RViz and DDS discovery work as
if Jazzy were installed natively.

## 0. Repository and SSH access

The scripts and aliases expect the repository at `~/Dev/UGV02`.

```bash
sudo apt install -y git
git clone https://github.com/danielnugroho/ugv02-mapper.git ~/Dev/UGV02

# SSH key for the rover (asks for the rover password once)
[ -f ~/.ssh/id_ed25519 ] || ssh-keygen -t ed25519
ssh-copy-id <user>@ugv02.local
ssh <user>@ugv02.local hostname      # must print "ugv02" without a password
```

To commit from this computer as well: `git config user.name/user.email` in the
clone and `gh auth login` (GitHub CLI) for pushing.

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

## 6. Operator session

Run the launcher on the **workstation host**. If it is missing from your path,
set `alias ugvsession="$HOME/Dev/UGV02/laptop/ugvsession"` with the path to
your checkout. The alias follows launcher updates when you pull the repository.

| Workstation command | What it does |
|---|---|
| `ugvsession sim` | Practise offline and test plans in **Missions**. No rover required. |
| `ugvsession drive` | Run pre-flight and open one console for driving, mapping and missions. |
| `ugvsession live` | Watch an existing session with read-only video and telemetry. |
| `ugvsession status` | Read rover health and launch state without starting the container. |
| `ugvsession stop` | Stop the shared ROS launch for everyone. Save the map first. The Pi stays on. |

`ugvsession drive` starts the container if needed. On a fresh launch,
[choose a map and starting pose](operator_console.md#choose-a-map).
Reconnecting keeps the active map. In the shared console, select
**Missions** to open the editor and **Mission control** to run a plan. To
practise, open **Missions** in `ugvsession sim`. See the
[operator guide](operator_console.md) for handover and shutdown.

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

With no arguments, `ugvsession` still opens the terminal tools below, including
SLAM and Nav2. `ugvsession core` starts the basic stack. Use `ugvsession --help`
for optional windows and terminal flags.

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

### Python console on the host

The [operator console](../laptop/ugv02-console/README.md) runs on the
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

For shared manual and mission control, [update the Pi checkout and rebuild](operations.md#7-updating-the-rover-software) before using the matching console. The [installed controller](drive_controller.md) owns all motor commands. The GUI reads telemetry and sends manual input over SSH.

The default video receiver uses GStreamer 1.22+ with H.264 and RTCP sender
timing. The virtual environment needs access to the system GI bindings.
An existing isolated environment can still use FFmpeg with H.264 decoding
and `-fps_mode`. That fallback only measures local frame age.
Set `UGV_VIDEO_BACKEND=gst` to require GStreamer or
`UGV_VIDEO_BACKEND=ffmpeg` to force FFmpeg. The default `auto` picks
GStreamer when the bindings and plugins are present. TCP is tried first.
Use `UGV_VIDEO_TRANSPORT=udp ugvsession live` to compare UDP. See the
[stationary camera test](operator_console.md#check-camera-delay-while-parked).

If the key is locked, unlock it in the workstation's SSH agent. Use that
same terminal to launch the GUI. The target defaults to `ugv02.local`
with the workstation username. Export `UGV_HOST` or `UGV_USER` if needed.

Use `ugvsession live` to observe a running launch. For manual
driving, use `ugvsession drive` and follow the [first drive procedure](operator_console.md#first-manual-drive).
Use `../ugvsession` wherever the guide says `ugvsession` if you skipped the
alias in §3. A warning that the Distrobox is missing concerns terminal
teleop and RViz. The GUI uses ROS on the rover.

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

- **`git pull --ff-only` refused** ("Not possible to fast-forward"): this
  computer has commits that are not on GitHub. Use `git pull --rebase` to put
  them on top of the new ones, then `git push`.
- **`git status` lists modified files:** keep them with
  `git stash && git pull --ff-only && git stash pop`, or throw them away with
  `git restore <file>`. If `stash pop` reports a conflict, resolve it before
  using `ugvsession`.
- **What needs doing after the pull** depends on what changed (see the list
  with `git diff --stat HEAD@{1}`):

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
