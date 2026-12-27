# UGV02 Operations Runbook

Day-to-day use: power up, run a session, drive, map, navigate, run missions,
update the software, shut down, and fix the common problems. Assumes a
workstation set up per [laptop_setup.md](laptop_setup.md).

---

## 1. Power up

1. Check both packs are charged (chassis ≈ 12.3 V when full). For long
   SLAM/Nav2 sessions, power the Pi from a 5 V / 5 A USB-C supply
   ([hardware_guide.md §3.1](hardware_guide.md#31-measurements-2026-11-29)).
2. First test after any change or a long break: **tracks off the ground**.
3. Switch on the Pi (brain pack), then the chassis.
4. Wait about a minute for the Pi to boot. `ugvsession drive` includes the pre-flight check.

## 2. Start a session

### Python operator console

Follow the [console setup](laptop_setup.md#python-console-on-the-host)
and [operator guide](operator_console.md). Keep the [printable reference](UGV02-driving-reference.pdf) handy.

| Workstation command | What it does |
|---|---|
| `ugvsession sim` | Practise offline and test plans in **Missions**. No rover required. |
| `ugvsession drive` | Run pre-flight and open one console for driving, mapping and missions. |
| `ugvsession live` | Watch an existing session with read-only video and telemetry. |
| `ugvsession status` | Read rover health and launch state without starting the container. |
| `ugvsession stop` | Stop the shared ROS launch for everyone. Save the map first. The Pi stays on. |

Select **Missions** in the simulator to [test plans](operator_console.md#plan-and-test-a-mission).
In `ugvsession drive`, select **Missions** and then **Mission control** for
[onboard execution](operator_console.md#run-a-managed-mission).
[Switch between manual and mission control](operator_console.md#switch-control-without-losing-the-map)
without stopping SLAM. A separate terminal launch is required
for terminal Nav2 goals and missions. Park and save any required map before
`ugvsession stop` when changing launches. Avoid running a second teleop.

### Standard terminal session

```bash
ugvsession            # SLAM + Nav2 (ugv_slam_launch.py)  — terminal tools
ugvsession core       # drivers + safety only (ugv_core_lidar.launch.py)
```

The pre-flight starts the container if needed and warns about missing
`/dev/rplidar`, missing `/dev/gpiochip4`, Pi under-voltage, or a launch that
is already running, and kills camera processes left over from a launch that
did not stop cleanly (see Troubleshooting). Then it opens:

| Window | Use it for |
|---|---|
| UGV02 rover launch | Live log of all rover nodes. **Ctrl+C here stops the rover stack.** |
| UGV02 rover health | Power/throttling, 5 V rail, temperature, WiFi signal, clock sync, disk |
| UGV02 dashboard | Batteries, sensor distances, SLAM/odom position |
| UGV02 goals & missions | Shell inside `ugv_brain` with a cheat sheet |
| UGV02 teleop (laptop) | Driving (keep it focused) |
| RViz | Map, costmaps, scan, plan; 2D Goal Pose |
| Browser | Camera, `http://ugv02.local:8889/cam` |

Options: `--no-teleop --no-rviz --no-camera --no-goals --no-dashboard
--no-health --htop --power-log` (`ugvsession --help`).

Manual equivalent (if the launcher is unavailable):

```bash
ssh -t <user>@ugv02.local 'cd ~/ugv02-mapper/ugv_bot && docker compose up -d'
ssh -t <user>@ugv02.local docker exec -it ugv_brain bash -ic 'ros2 launch ugv_bringup ugv_slam_launch.py'
distrobox enter ugv-dev -- bash -ic 'rviz2 -d ~/Dev/UGV02/laptop/ugv02_nav.rviz'   # RViz (SLAM layout)
distrobox enter ugv-dev -- bash -ic ugvdrive      # teleop
ssh -t <user>@ugv02.local docker exec -it ugv_brain bash -ic 'ros2 run ugv_bringup ugv_dashboard'
```

## 3. Drive (teleop)

### GUI controls

On **Monitor**, click **Arm drive**. Hold one key from the table below or
drag the stick. Releasing the control requests zero and preserves the stock
deceleration ramp. The red **Stop motion** button stops and keeps the drive
armed. **Space** or **Esc** stops and disarms.

- **Armed · paused** means release the old control, wait for **Drive armed**
  and give a fresh input. A 500 ms command timeout pauses motion. It does
  not require another click on **Arm drive**.
- **Drive locked** requires arming again after a window change, opening
  **Missions**, **Sensors** or **Session**, a directional obstruction, or **Space** or **Esc**.
  New sessions start locked.

See [drive and stop](operator_console.md#drive-and-stop) for the tuned
commands, directional checks and the right-side antenna return.

### Terminal controls

| Key (hold) | Motion |
|---|---|
| W / S | Forward / backward, 0.3 m/s |
| A / D | Arc left / right (0.15 m/s + 0.10 rad/s) |
| Q / E | One-sided pivot left / right, ±0.25 rad/s (inner track stopped) |
| *release* | Stop (dead-man: no key for 0.6 s → zero velocity) |
| Ctrl+C | Quit teleop |

There is **no** quit-on-Q or stop-on-Space in teleop (older docs were wrong).
The default [stop distances](drive_controller.md#stop-distances) are below
30 cm for front LiDAR, below 15 cm for rear LiDAR and at or below 15 cm
for either front sonar. Motion ramps up and down. Use **only one teleop at
a time** and close it before starting a mission or Nav2 goal.

## 4. Mapping (SLAM)

With `ugvsession drive`, [choose a map](operator_console.md#choose-a-map)
at startup. Use **New map** for a survey, **Continue mapping** to extend a
saved map or **Localisation only** to navigate against a saved map. For
either saved mode, select the starting position and heading in the GUI.
Check **Monitor** for agreement between the live scan and the walls. Allow about
three seconds for a fresh occupancy grid after mapping new space. The
live LiDAR overlay and position can update between grid rebuilds.
If the points move away from existing walls, check the
[SLAM timing and queue indicators](operator_console.md#slam-performance).
Before saving, park and wait for any backlog to drain and for a new grid
to appear. Use [Session → Save map](operator_console.md#save-and-finish)
and check the connection log for success before stopping the launch.

Both mapping modes provide [frontier hints](operator_console.md#frontier-preview)
in manual control. With the matching Pi and console installed, use
**Mission control → Explore** for [frontier exploration](operator_console.md#frontier-exploration).
One confirmation covers successive ordinary `G` goals, alternative
viewpoints and an automatic return to the map origin (`G 0 0`), even
with incomplete coverage. Confirm where the origin lies before starting.
Nav2 recovery can request repeated 50 cm backups. Keep the rover and
the area behind it in sight even between goals. **Supervised** (default)
pauses on link loss. **Independent** can continue mapping and returning
with the console disconnected. You can only send **Pause** or **Abort**
while connected. Rejoin with `ugvsession drive`. If the return fails,
inspect the route before choosing **Retry return** or manual control.
The map stays open for inspection and saving.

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

For a **terminal session**, the existing shell aliases still save separate
exports under `/root/ros2_ws/maps/`. These files are local to the container
and do not appear in the GUI map list.

1. Start `ugvsession` (SLAM mode). In RViz the map grows as you drive.
2. Drive slowly, close loops (return to known places) so SLAM can correct drift.
3. Save, in the goals & missions window (inside the container):
   ```bash
   savemap        # /root/ros2_ws/maps/ugv02_map.pgm + .yaml
   savegraph      # SLAM Toolbox pose graph (for continuing later)
   ```
4. Copy the files out of the container — they are lost if the container is
   recreated:
   ```bash
   ssh <user>@ugv02.local 'mkdir -p ~/maps && docker cp ugv_brain:/root/ros2_ws/maps/. ~/maps/'
   scp -r <user>@ugv02.local:maps ./maps-$(date +%F)     # to the workstation
   ```

## 5. Navigate (Nav2)

For §§5 and 6, use the standard launch with `ugvsession --no-teleop`.
The [rover controller](drive_controller.md) in manual mode inhibits motion from Nav2, missions and other ROS drive publishers. Seeing a Nav2 node in **Session** only confirms its
presence.

- RViz: select **2D Goal Pose**, click the target on the map and drag to set
  the heading. Watch the green global plan and the yellow lookahead point.
- Shell (goals window):
  ```bash
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}"
  ```
- Health check: `ros2 lifecycle get /bt_navigator` → `active [3]`.
- Recovery is Wait / BackUp 0.5 m / clear costmaps — never Spin (brownout).
  Narrow corridors can still get it stuck; drive out with teleop.

## 6. Missions

```bash
ros2 run ugv_bringup mission_executor --ros-args \
  -p mission_file:=/root/ros2_ws/src/ugv_bringup/missions/nav2_test.txt
pkill -f mission_executor        # from another shell
```

Abort keys in the mission window: Space, Esc, Q, Ctrl+C. File format and the
calibration sequence: [mission_executor_reference.md](mission_executor_reference.md).
Odometry calibration: [calibration_reference.md](calibration_reference.md).

## 7. Updating the rover software

The rover runs the code in `~/ugv02-mapper` (a pull-only clone of GitHub);
the container mounts `ugv_bot/src` from there.

```bash
# 1. On a workstation: edit, test, commit, push
git push

# 2. On the rover: pull and rebuild
ssh <user>@ugv02.local 'cd ~/ugv02-mapper && git pull --ff-only'
ssh -t <user>@ugv02.local docker exec -it ugv_brain bash -ic rebuild

# 3. Restart the stack
ugvsession stop
# Run ugvsession drive for manual driving or ugvsession for terminals.
```

- Changes confined to the laptop launcher, console or guides only require a workstation update.
- Rover Python, launch or configuration changes require a pull and rebuild.
- `Dockerfile` changes (new apt/pip packages): on the rover
  `cd ~/ugv02-mapper/ugv_bot && docker compose build && docker compose up -d`
  (recreates the container — copy out maps first), then `rebuild`.
- Rover host scripts in `utilities/` take effect after `git pull`.
- Other operator computers pull separately:
  [laptop_setup.md § Updating the workstation repo](laptop_setup.md#7-updating-the-workstation-repo).
- ESP32 firmware: not managed yet, see [roadmap.md](roadmap.md).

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
3. Run `ssh -t ugv02.local sudo poweroff` from the laptop. If your rover username differs, use `ssh -t <user>@ugv02.local sudo poweroff`. Wait for the Pi to halt (about 15 seconds).
4. Switch off the chassis, then the brain pack.
5. Timed wake instead of poweroff: `piwake 3600` (shuts down and wakes after 1 h via the RTC; defined in the container's `.bashrc`, host setup in [UGV02_SOP.md](UGV02_SOP.md) §6.2).

## 10. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `ugvsession drive` pre-flight reports rover unreachable | Rover off, not on WiFi, or `ugv02.local` (mDNS) not resolving — try its IP from the router |
| No rover topics on the workstation | Launch not running; `echo $ROS_DOMAIN_ID` must be 0; ufw rule missing; `ros2 daemon stop` and retry |
| `virtual_bumper` dies: "can not open gpiochip" | `/dev/gpiochip4` alias gone (unscoped udevadm trigger). `ssh -t <user>@ugv02.local 'sudo udevadm trigger --action=add --subsystem-match=gpio'` or reboot, then relaunch |
| `/dev/rplidar` missing, container won't start | Replug LiDAR, or `sudo udevadm trigger --action=add --subsystem-match=tty` (never bare) |
| Ultrasonics stuck at 2.0/4.0 m | Blinka/gpiozero conflict ([system_documentation §10.1](system_documentation.md#101-blinka-vs-gpiozero-gpio-conflict)) or wiring |
| Health window shows UNDER-VOLTAGE NOW | Brain pack can't supply full load; plug in a 5 V/5 A supply, charge, or stop Nav2 |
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
