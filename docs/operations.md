# UGV02 Operations Runbook

[Documentation index](README.md) · [Terminal sessions](#standard-terminal-session) · [Pi updates](#7-updating-the-rover-software) · [Wi-Fi](#pi-wi-fi-and-command-timeouts) · [Troubleshooting](#10-troubleshooting)

Use this guide for power, terminal tools, map storage, updates and faults.
Start with [workstation setup](laptop_setup.md). For normal driving,
mapping and missions use the [operator guide](operator_console.md).

## 1. Power up

1. Check both packs. Battery percentages are estimates. Review the
   [measured Pi power limits](hardware_guide.md#31-measurements-2026-11-29)
   before a long survey.
2. After a change or a long break, start with the [tracks off the ground](operator_console.md#first-manual-drive).
3. Switch on the Pi (brain pack), then the chassis.
4. Wait about a minute for the Pi to boot. `ugvsession drive` includes the pre-flight check.

## 2. Start a session

### Python operator console

Choose a [console command](operator_console.md#start-a-session).
A shared GUI launch handles manual driving, [managed missions](operator_console.md#run-a-managed-mission)
and [Explore](operator_console.md#frontier-exploration). Use [control handover](operator_console.md#switch-control-without-losing-the-map)
to keep the same SLAM session. **An Independent run can continue after
disconnection.** Check for a running plan before changing launches.

### Standard terminal session

```bash
ugvsession            # SLAM + Nav2 (ugv_slam_launch.py)  — terminal tools
ugvsession core       # drivers, safety, IMU and camera, without EKF/SLAM/Nav2
```

The pre-flight starts the container if needed and warns about missing
`/dev/rplidar`, missing `/dev/gpiochip4`, Pi under-voltage, or a launch that
is already running, and kills camera processes left over from a launch that
did not stop cleanly. See [troubleshooting](#10-troubleshooting) and
[compatibility commands](laptop_setup.md#compatibility-and-terminal-tools).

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
without starting another. Before switching between a console launch,
terminal SLAM and core, end any run, disarm, [save the map](#4-mapping-slam)
and confirm standstill. Use `ugvsession stop` once everyone is finished.

Optional flags include `--no-teleop --no-rviz --no-camera --no-goals --no-dashboard
--no-health --htop --power-log` (`ugvsession --help`).

If the launcher is unavailable, use a Pi shell for the container. After
checking that no launch is running, start the terminal stack in one window.
Run the dashboard in a second Pi shell. Source the Jazzy environment on the
workstation for RViz. Keep teleop closed when sending goals.

```bash
# Pi host, window 1
cd ~/ugv02-mapper/ugv_bot
docker compose up -d
docker exec -it ugv_brain bash -ic 'ros2 launch ugv_bringup ugv_slam_launch.py'

# Pi host, window 2
docker exec -it ugv_brain bash -ic 'ros2 run ugv_bringup ugv_dashboard'

# Workstation after terminal setup
distrobox enter ugv-dev -- bash -ic ugvrviznav
```

## 3. Drive (teleop)

### Terminal controls

Use one velocity source. Keep the teleop terminal focused and hold the
[same six direction keys as the GUI](operator_console.md#drive-and-stop).
The terminal waits up to 0.6 s for a repeat before requesting zero. Allow
room for the wheels to slow down. The [directional stops](drive_controller.md#stop-distances)
remain active.

**Q pivots left. Ctrl+C exits teleop.** Space is a GUI stop key. Quit
teleop and check standstill before starting a mission or sending a Nav2
goal. For the console's lock, pause and stop controls, see
[manual recovery](operator_console.md#recover-from-a-pause).

## 4. Mapping (SLAM)

### GUI snapshots

[Choose a map](operator_console.md#choose-a-map) before the survey.
After manual mapping or [Explore](operator_console.md#frontier-exploration),
[save explicitly](operator_console.md#save-and-finish) before stopping SLAM.
An automatic return to map origin leaves the map open and unsaved.

The console saves each version in its own directory under
`/root/ros2_ws/src/.ugv02-maps/` in `ugv_brain`. The Pi stores that directory
in the checkout at `ugv_bot/src/.ugv02-maps/`. Rebuilding or recreating the
container keeps the files. Git ignores them. Back up the **whole directory**
before replacing the checkout or storage. Each named folder contains
`map.yaml`, `map.pgm`, `graph.posegraph`, `graph.data` and `manifest.json`.
The image provides the preview. SLAM needs the graph and scan data to
resume. Keep all five files together and unchanged.

Use the [map picker](operator_console.md#rename-or-delete-a-saved-map)
to rename or permanently delete a complete snapshot while the launch is
stopped. The Pi shares the launch lock between startup and these changes.
It checks the previewed folder's identity, the five filenames and the
manifest checksums before changing the directory. Extra files or symlinks
prevent the operation. Renaming never replaces an existing directory.

### Terminal exports

The terminal aliases save separate exports under `/root/ros2_ws/maps/`. These files are local to the container
and do not appear in the GUI map list.

1. Start `ugvsession` (SLAM mode). In RViz the map grows as you drive.
2. Drive slowly, close loops (return to known places) so SLAM can correct drift.
3. Save, in the goals & missions window (inside the container):
   ```bash
   savemap        # /root/ros2_ws/maps/ugv02_map.pgm + .yaml
   savegraph      # SLAM Toolbox pose graph (for continuing later)
   ```
4. On the workstation, copy the exports out before recreating the container.
   Use the [SSH settings](laptop_setup.md#0-repository-and-ssh-access)
   for this rover.
   ```bash
   target="${UGV_USER:-$USER}@${UGV_HOST:-ugv02.local}"
   ssh "$target" 'mkdir -p ~/maps && docker cp ugv_brain:/root/ros2_ws/maps/. ~/maps/'
   scp -r "$target:maps" "./maps-$(date +%F)"
   ```

## 5. Navigate (Nav2)

Use `ugvsession --no-teleop` with [ROS control](drive_controller.md#choose-a-starting-mode).
A running Nav2 node alone does not grant drive control. Verify localisation,
the target and the full path before sending a goal.

- RViz: select **2D Goal Pose**, click the target on the map and drag to set
  the heading. Watch the green global plan and the yellow lookahead point.
- Shell (goals window):
  ```bash
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}"
  ```
- Health check: `ros2 lifecycle get /bt_navigator` → `active [3]`.
- The [behaviour tree](../ugv_bot/src/ugv_bringup/config/ugv02_nav_to_pose.xml)
  can request 0.50 m backups, clear costmaps, wait and replan. It omits
  Spin. Cancel the active goal and verify standstill before teleop.

## 6. Missions

For a GUI launch, use [managed missions](operator_console.md#run-a-managed-mission).
For a ROS launch, follow the [terminal prerequisites, command and abort keys](mission_executor_reference.md#how-to-run).
The terminal executor ignores GUI policy comments. Check every target
against the current map, including the [example missions](mission_executor_reference.md#mission-file-location).
Run [odometry calibration](calibration_reference.md) separately.

## 7. Updating the rover software

Documentation-only edits need no Pi rebuild. For onboard changes, test the
workstation checkout, review the diff for private data and publish the
intended commit when authorised. Use matching Pi and console builds for
protocol 4. Each [workstation updates separately](laptop_setup.md#7-updating-the-workstation-repo).

1. Check `ugvsession status` and coordinate with other operators. End any
   running or paused mission or Explore run, disarm, verify standstill,
   save the map and close the console. An Independent run may still be
   moving with the GUI closed.
2. If a launch is running, use `ugvsession stop` and verify `launch: none`
   with `ugvsession status`. The container can remain up. Confirm that
   the Pi checkout is clean and compare the target commit with GitHub.
3. For package, launch or parameter changes, run the following from the
   workstation. Substitute the configured SSH target if needed.

   ```bash
   ssh ugv02.local 'cd ~/ugv02-mapper && git status -sb && git rev-parse HEAD'
   # Continue only with a clean checkout on main.
   ssh ugv02.local 'cd ~/ugv02-mapper && git pull --ff-only && git rev-parse HEAD'
   ssh ugv02.local 'cd ~/ugv02-mapper/ugv_bot && docker compose up -d'
   ssh ugv02.local 'docker exec ugv_brain bash -lc "source /opt/ros/jazzy/setup.bash && cd /root/ros2_ws && colcon build"'
   ssh ugv02.local 'docker exec ugv_brain bash -lc "source /root/ros2_ws/install/setup.bash && ros2 pkg prefix ugv_bringup"'
   ```

4. Verify the expected commit and successful build. Leave the launch
   stopped until the operator starts `ugvsession drive`. Check the running
   profile, map alignment, fresh sensors and drive lock before motion.

For image dependencies or changed mounts, follow the
[container procedure](../ugv_bot/DOCKER_README.md) first. Back up terminal
exports before any container recreation. Host utilities update with the
checkout. Deployed camera files have a separate path below.

### Camera server settings

You can test the new receiver with the existing camera server first.
The [MediaMTX configuration](../videolink/mediamtx.yml) in this checkout
is a template. Docker mounts **`~/videolink/mediamtx.yml` on the Pi**
as `/root/mediamtx.yml`. A Git pull or ROS rebuild alone leaves that file
unchanged.

From the workstation repository root, compare the deployed file with
the template. Replace the host if needed.

```bash
ssh ugv02.local 'cat ~/videolink/mediamtx.yml' | diff -u - videolink/mediamtx.yml
```

Park, save any required map, coordinate with other operators and stop the
launch with `ugvsession stop`. On the Pi, back up the deployed file and
merge just these changes, preserving site-specific settings and the
installed MediaMTX version's syntax.

```bash
cd ~/videolink
cp -p mediamtx.yml "mediamtx.yml.bak.$(date +%Y%m%d-%H%M%S)"
nano mediamtx.yml
```

- Change the global `writeQueueSize` from 512 to **128** outgoing packets.
  This affects all readers. A smaller queue can drop packets on busy links.
- Under `paths` → `cam`, set `rpiCameraFPS: 10`, `rpiCameraIDRPeriod: 10`
  and `rpiCameraBitrate: 670000`. This keeps one refresh frame per second
  and reduces the bitrate target from 1 Mbps to 670 kbps. Actual traffic
  depends on the scene and protocol overhead. Keep 320 × 240, software
  H.264 and both UDP and TCP enabled.

The receiver uses the timestamp reported by MediaMTX. Versions that
support [original camera timestamps](https://mediamtx.org/docs/features/absolute-timestamps)
can preserve them with `useAbsoluteTimestamp: true` on the camera path.
Check the installed version's configuration reference first. The template
omits that option for compatibility with older servers. Always compare
against a visible stopwatch to include camera and physical display delay.

Check the file visible to the container with
`docker exec ugv_brain grep -E 'writeQueueSize|rpiCamera(IDRPeriod|FPS|Bitrate)' /root/mediamtx.yml`.
The default IDR value can still be 60. Check the **cam** override.
If the mount shows old values after an editor replaced the file, restart
the idle container with `docker restart ugv_brain` and check again.
Start the normal launch with drive locked and repeat the
[stationary test](operator_console.md#check-camera-delay-while-parked).
To roll back, stop the launch, restore the saved file, verify the mount
and relaunch. No ROS rebuild is needed for these settings.

### Pi Wi-Fi and command timeouts

On 26 December 2026, **Command timed out** appeared 35 times in six bursts.
While parked we found that the access point was asking the Pi to look for
another radio. A scan started about every 23 seconds and lasted about
4.7 seconds. During one scan a separate test missed the 500 ms renewal
deadline. See the [measurements and limitations](development_history.md#2026-12-26--pi-wi-fi-and-command-timeouts).
Other delays can cause the same warning.

The rover uses two settings on the Pi host. Neither changes the 500 ms
drive deadline, the 1,000 ms video check or the ROS launch.

1. [NetworkManager's BSSID setting](https://networkmanager.dev/docs/api/latest/settings-802-11-wireless.html)
   pins the Wi-Fi profile to the current access point's radio and suppresses
   normal roaming scans. **Pinning alone left the periodic scans running.**
2. A [NetworkManager dispatcher script](https://networkmanager.dev/docs/api/latest/NetworkManager-dispatcher.html)
   disables 802.11v BSS Transition Management (BTM) in `wpa_supplicant`
   when that profile connects on `wlan0`. This stops the Pi acting on the
   access point's steering requests. The script restores BTM on disconnect.

**Changing routers or bands?** [Undo both settings](#restore-roaming) first. Two radios can
share a network name and have different BSSIDs. If the pinned radio is
unavailable, use Ethernet or a local Pi terminal. Keep network names,
radio addresses and profile UUIDs out of the public repo.

#### Verify while parked

Run on the Pi host. Compare the saved BSSID to the address after
`Connected to`. Expect `disable_btm` to read `1`. The last command listens
for 90 seconds without requesting a scan. Look for a repeating pattern.
Scans during connection or a manually requested search are still possible.

```bash
profile=$(nmcli -g GENERAL.CON-UUID device show wlan0)
nmcli -e no -g 802-11-wireless.bssid connection show uuid "$profile"
/usr/sbin/iw dev wlan0 link
sudo /usr/sbin/wpa_cli -i wlan0 get disable_btm
timeout 90s stdbuf -oL /usr/sbin/iw event -t | grep -E 'wlan0 .*scan (started|finished|aborted)'
```

#### Restore after a Pi reimage

Park and disarm before changing Wi-Fi. Use a Pi terminal or Ethernet
because reconnecting interrupts wireless access. These steps assume the
tested setup with NetworkManager, `wpa_supplicant`, `iw` and one preferred
radio. Connect to that radio first. Check that `get disable_btm` above
returns `0` on the fresh installation. The script below skips unrelated
profiles. It refuses to overwrite an existing dispatcher file.

```bash
(
  set -eu
  sudo -v
  radio=$(/usr/sbin/iw dev wlan0 link | awk '$1=="Connected" && $2=="to" {print $3}')
  test -n "$radio"
  profile=$(nmcli -g GENERAL.CON-UUID device show wlan0)
  printf '%s\n' "$profile" | grep -Eq '^[0-9a-fA-F-]{36}$' || exit 1
  hook=/etc/NetworkManager/dispatcher.d/90-ugv02-wifi
  test ! -e "$hook" && test ! -L "$hook" || exit 1
  sed "s/PROFILE_UUID/$profile/" <<'SCRIPT' | sudo -n install -o root -g root -m 0755 /dev/stdin "$hook"
#!/bin/sh
# Pi host only. Ignore AP steering on this rover profile and restore it on disconnect.
[ "$1" = wlan0 ] && [ "$CONNECTION_UUID" = "PROFILE_UUID" ] || exit 0
case "$2" in
    up)   disabled=1 ;;
    down) disabled=0 ;;
    *)    exit 0 ;;
esac
/usr/sbin/wpa_cli -i wlan0 set disable_btm "$disabled" | /usr/bin/grep -qx OK
SCRIPT
  sudo nmcli connection modify uuid "$profile" 802-11-wireless.bssid "$radio"
  sudo nmcli connection up uuid "$profile" ifname wlan0
)
```

Repeat the parked checks after reconnection. No ROS rebuild is needed.

#### Restore roaming

On the Pi host, list the saved profiles and copy the affected Wi-Fi
profile's UUID. This works even if the old access point is gone. Move
the dispatcher out of its directory before clearing the pin. This procedure
checks the UUID against the installed hook and resets the live BTM setting
only if that profile is active.

```bash
(
  set -eu
  nmcli -f NAME,UUID,TYPE connection show
  read -r -p "Rover Wi-Fi profile UUID? " profile
  printf '%s\n' "$profile" | grep -Eq '^[0-9a-fA-F-]{36}$' || exit 1
  test "$(nmcli -g connection.type connection show uuid "$profile")" = 802-11-wireless
  hook=/etc/NetworkManager/dispatcher.d/90-ugv02-wifi
  grep -Fq "$profile" "$hook" || exit 1
  sudo mv --backup=numbered "$hook" /root/90-ugv02-wifi.disabled
  if [ "$(nmcli -g GENERAL.CON-UUID device show wlan0)" = "$profile" ]; then
    sudo /usr/sbin/wpa_cli -i wlan0 set disable_btm 0
  fi
  sudo nmcli connection modify uuid "$profile" 802-11-wireless.bssid ""
  sudo nmcli connection up uuid "$profile" ifname wlan0
)
```

Confirm the saved BSSID is empty and `get disable_btm` returns `0`.

## 8. Several workstations

Any workstation on the LAN with the setup from
[laptop_setup.md](laptop_setup.md) can join. Rules:

- One rover launch (the second `ugvsession` follows the existing log instead
  of starting another).
- Only one console controls the rover. Additional viewers use `ugvsession live`. For terminal observers, use `ugvsession --no-teleop`.
- RViz, dashboard, health, camera can be open on several machines.
- `ugvsession stop` from any machine stops the stack for everyone.

## 9. Shut down

1. Park and verify standstill. In the GUI, end the mission or disarm manual drive with **Space**.
   [Save any required map](operator_console.md#save-and-finish) and close the window. In the terminal workflow, quit teleop
   with Ctrl+C and close RViz.
2. When all operators have finished, run `ugvsession stop`. Confirm that `ugvsession status` shows `launch: none`.
3. Run `ssh -t ugv02.local sudo poweroff` from the laptop. If your rover username differs, use `ssh -t USER@ugv02.local sudo poweroff`. Wait for the Pi to halt (about 15 seconds).
4. Switch off the chassis, then the brain pack.

## 10. Troubleshooting

### Chassis interruption

A responsive Pi does not prove that the chassis is powered or the pose is
valid. If wheel feedback disappears, **Waiting for chassis** appears, or
the pose jumps, stop the run and verify physical standstill. Keep clear
of the tracks and isolate motor power if necessary. Avoid issuing another
goal, retrying home or saving over a known-good map.

Inspect the original pause in **Session → Connection log**, the wheel
readings and the map. After restoring power, verify fresh chassis packets,
stopped wheels, both safety feeds and scan alignment. Discontinuous counters
can corrupt odometry and the map. If the pose or grid jumped, end the run
and start a new map or relocalise on a known-good snapshot before driving.
[Task C](roadmap.md#task-c--chassis-odometry) remains open.

### Other symptoms

| Symptom | Cause / fix |
|---|---|
| `ugvsession drive` pre-flight reports rover unreachable | Rover off, not on WiFi, or `ugv02.local` (mDNS) not resolving — try its IP from the router |
| No rover topics on the workstation | Launch not running; `echo $ROS_DOMAIN_ID` must be 0; ufw rule missing; `ros2 daemon stop` and retry |
| `virtual_bumper` reports "can not open gpiochip" | Check the [Pi GPIO alias and recovery procedure](../ugv_bot/DOCKER_README.md#troubleshooting) before relaunching. |
| `/dev/rplidar` missing, container won't start | Check the USB connection and follow the [LiDAR device rule procedure](UGV02_SOP.md#3-install-docker-and-the-project). |
| Ultrasonics stuck at 2.0/4.0 m | Blinka/gpiozero conflict ([system_documentation §10.1](system_documentation.md#101-blinka-vs-gpiozero-gpio-conflict)) or wiring |
| Health window shows UNDER-VOLTAGE NOW | Park and inspect [the Pi supply under load](hardware_guide.md#31-measurements-2026-11-29). Check chassis power separately. |
| GUI shows **Command timed out** | Stay on **Monitor**, release and wait for **Drive armed**. Give a fresh input. For recurring bursts, check [Pi Wi-Fi scans](#pi-wi-fi-and-command-timeouts) and the [recovery guide](operator_console.md#recover-from-a-pause). Opening **Session** to read the log disarms the drive. |
| GUI reports **No shared console socket** or missing relay | Check the launch mode. Update the rover package and the GUI together. Save the map before stopping any launch. |
| ROS drive paused or **Other velocity source** | Inspect `/safety/drive_state`, stop competing publishers and follow the [recovery procedure](drive_controller.md#recover-from-a-stop). |
| RViz: yellow fog / giant shapes | Odometry covariance drawing on; disable it (layouts ship with it off) |
| RViz: TF extrapolation errors | Clock skew; `chronyc tracking` on both machines |
| RViz map blank | Fixed Frame must be `map` (SLAM layout); SLAM needs a few seconds after launch |
| Nav2 goal rejected / nothing happens | `ros2 lifecycle get /bt_navigator`; check the launch log for Nav2 errors |
| Rover spins in recovery | Custom BT not loaded (`default_nav_to_pose_bt_xml` in nav2_params.yaml) |
| Camera shows "stream not found, retrying" | A camera helper left behind after a launch can keep the IMX296 busy. Run `ugvsession check` to clear orphaned helpers. The same cleanup runs during `ugvsession drive`, standard terminal startup and `ugvsession stop`. The read-only viewer leaves the camera processes alone. |
| Container missing after reboot | `docker compose up -d` in `~/ugv02-mapper/ugv_bot` (ugvsession does it) |
