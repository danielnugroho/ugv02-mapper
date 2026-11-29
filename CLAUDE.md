# CLAUDE.md — maintainer guide for AI assistants (and humans)

This file is read automatically by Claude Code at the start of a session. It
tells you what this project is, how to reach the hardware, and the rules and
gotchas that cost hours to learn. **Read `docs/README.md` next** — it maps
every document to the situation it is for.

The owner works on this project part-time and relies on these documents
instead of memory. Keep them current: whenever you change behaviour, fix a
problem, or learn a fact about the hardware, update the matching doc in the
same commit and add a line to `docs/development_history.md`.

## What this is

UGV02 is an indoor mapping/navigation rover: Waveshare UGV02 tracked chassis
(ESP32 motor controller, stock firmware) + Raspberry Pi 5 running ROS 2
**Jazzy** in Docker (container `ugv_brain`), with RPLidar C1, BNO085 IMU,
2× RCWL-1601 ultrasonics, IMX296 camera, and two 3S 18650 UPS packs.
Stack: serial_bridge → EKF (robot_localization) → SLAM Toolbox (sync) → Nav2
(SmacPlanner2D + Regulated Pure Pursuit, custom brownout-safe BT).

## Where things are

| What | Where |
|---|---|
| ROS 2 package | `ugv_bot/src/ugv_bringup/` (nodes in `ugv_bringup/`, params in `config/`, launch in `launch/`) |
| Per-rover calibration | `ugv_bot/src/ugv_bringup/config/rover_params.yaml` (wheel_base 0.175, dist_scale 0.01003) |
| Shared constants | `ugv_bot/src/ugv_bringup/ugv_bringup/utils/constants.py` |
| Container definition | `ugv_bot/Dockerfile`, `ugv_bot/docker-compose.yaml` |
| Operator workstation tools | `laptop/ugvsession` (opens all windows), `laptop/*.rviz` |
| Rover host utilities | `utilities/` (`rover_health.sh`, `monitor_power.sh`, sensor tests) |
| Current-state reference | `docs/system_documentation.md` (supersedes the v2.0 .docx) |
| Wiring (authoritative) | `docs/wiring_reference.md` |

## Reaching the machines

- Rover: `ssh <user>@ugv02.local` (Pi 5, Debian 13 trixie). Repo clone at
  `~/ugv02-mapper` (pull-only, HTTPS). Container mounts
  `~/ugv02-mapper/ugv_bot/src` → `/root/ros2_ws/src`.
- Run ROS commands on the rover: `docker exec ugv_brain bash -c "source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash && ..."`
- Workstation ROS: inside the `ugv-dev` distrobox (Jazzy), e.g.
  `distrobox enter ugv-dev -- bash -c 'source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=0; ros2 topic list'`.
  Do not use a host ROS of a different distro to talk to the rover.
- `ROS_DOMAIN_ID=0` everywhere (the rover leaves it unset = 0).
- Quick state: `laptop/ugvsession check` and `laptop/ugvsession status`.

## Rules

1. **Verify before committing.** The owner wants changes checked against the
   live rover (or at least the code) before any commit, and every push
   reviewed for secrets. The repo is **public** (GPLv3).
2. **Never commit**: WiFi SSIDs/passwords, MAC addresses, tokens, the owner's
   email in docs, home-location details (e.g. timezone), `todo.txt`,
   `info.txt`, `jazzy-container-ros2.txt` (private notes, already in
   `.gitignore`), the `videolink/mediamtx` binary, `ugv_bot/src/sllidar_ros2/`.
3. **Workflow**: edit on a workstation → commit → push → on the rover
   `cd ~/ugv02-mapper && git pull` → `docker exec -it ugv_brain bash -ic rebuild`
   → restart the launch. Never edit code directly on the rover.
4. Commit messages end with the Co-Authored-By trailer the session provides.
5. Ask before destructive actions on the rover (removing containers/images,
   deleting files, `sudo` changes). `sudo` needs the owner's password — give
   them the exact command to run.
6. Only one `/cmd_vel` publisher at a time (teleop OR mission OR Nav2).
   Never start motion commands without the owner confirming the rover is safe
   to move (tracks lifted or clear floor).

## Gotchas (each one cost real debugging time)

- **Unscoped `sudo udevadm trigger` breaks the ultrasonics.** It replays all
  rules as "change", which deletes the `/dev/gpiochip4 → gpiochip0` alias
  from `/usr/lib/udev/rules.d/60-gpiochip4.rules`; the container's gpiozero
  2.0.1 hard-codes chip 4 on Pi 5, so `virtual_bumper` dies with
  "can not open gpiochip". Always use `--action=add --subsystem-match=tty`.
  Restore with `--action=add --subsystem-match=gpio` or reboot.
- **Pi under-voltage under full load.** With SLAM+Nav2 running on the brain
  battery the 5 V rail was measured at 4.68 V (`throttled=0x50005`, CPU
  capped at 1000 MHz). Check `utilities/rover_health.sh`; use a 5 V/5 A
  supply for long sessions.
- **Pivot turns brown out the chassis battery.** `serial_bridge` converts
  pure rotation into one-sided pivots; the Nav2 BT has no Spin recovery.
  Don't reintroduce either.
- **Blinka vs gpiozero**: `virtual_bumper` must set `LGPIOFactory` before
  importing `DistanceSensor`, and `bno085_imu` starts 3 s later (TimerAction).
- **SLAM Toolbox is a LifecycleNode**; launched as a plain Node it silently
  does nothing.
- **Only one odom→base_link publisher**: with the EKF running,
  `serial_bridge` must have `publish_tf: false` (rover_params.yaml).
- **RViz covariance**: serial_bridge publishes 1e6 variances for z/roll/pitch;
  RViz Odometry displays must have covariance drawing off.
- **Teleop keys**: W/S/A/D, Q/E = one-sided pivots (NOT quit), release key =
  stop (0.6 s dead-man), Ctrl+C = quit. Mission executor abort keys are
  Space/Esc/Q/Ctrl+C — different program, different keys.
- **Closing the launch window can orphan the camera helper.** `mtxrpicam`
  survives its mediamtx and keeps the IMX296 open; the next launch's camera
  page says "stream not found". `ugvsession check`/`stop` clean it up.
- `docker-compose` (v1) is not installed; use `docker compose`.
- **Adafruit pip packages are pinned** in the Dockerfile (Blinka 8.69.0,
  bno08x 1.3.1). Blinka 10.x needs `gpiod` and crashes `bno085_imu`. After any
  image rebuild, verify IMU data *and* both ultrasonics.
- Rollback image: `ugv_bot:2026-02` (pre-Nov-2026 packages), see
  `ugv_bot/DOCKER_README.md`. Record package versions after every rebuild in
  `~/ugv_brain_backup/package_versions_<date>.txt` on the rover.
- Non-login SSH PATH lacks `/usr/sbin` (e.g. `iw`).
- WiFi: internal WiFi is **enabled** (wlan0, the `ugv02.local` address);
  the USB dongle is wlan1. Older docs say internal WiFi is disabled.

## Checking your work

- Rover nodes healthy: launch log has no `process has died`; `/scan` ≈ 10 Hz,
  `/odom` ≈ 20 Hz, `/safety/dist_left|right` publishing.
- From the workstation: `ros2 topic list` shows ~23 topics (core) or ~65
  (SLAM+Nav2).
- Docs: every relative link resolves (see the link-check snippet in
  `docs/README.md`).
