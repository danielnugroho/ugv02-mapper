# UGV02 rover container

[Documentation index](../docs/README.md) · [Build](#build-and-verify) · [Rollback](#before-replacing-a-container) · [Troubleshooting](#troubleshooting)

Run these commands on the Pi host unless a step names a container shell.
For an empty system follow [the Pi rebuild guide](../docs/UGV02_SOP.md)
first. For a source-only update follow [the deployment steps](../docs/operations.md#7-updating-the-rover-software).
No ROS launch runs during a build.

## What persists

| Location | Purpose and lifetime |
|---|---|
| [Dockerfile](Dockerfile) | Builds `ugv_bot:latest` from `ros:jazzy-ros-base` with Nav2, SLAM Toolbox, robot_localization, device libraries and the compiled Slamtec driver. |
| [docker-compose.yaml](docker-compose.yaml) | Starts `ugv_brain` with host networking, privileged device access and an idle process. No automatic restart or motion. |
| `./src` on the Pi → `/root/ros2_ws/src` | Source for `ugv_bringup`, optional local `sllidar_ros2`, private GUI snapshots in `.ugv02-maps` and profiles in `.ugv02-profiles`. Persists across container recreation. |
| `~/videolink/mediamtx` and `mediamtx.yml` | Separate host files mounted individually under `/root`. Check the absolute host paths before startup. Pulling the repository does not update deployed camera files. |
| `/root/ros2_ws/{build,install,log,maps}` | Container-local. Rebuild the package after recreation. Copy terminal map exports out before replacing the container. |

The source mount covers the image's driver source. Its compiled driver
remains available under `install`. If the Pi also has a separate driver clone
under `src/sllidar_ros2`, a full build sees both packages. Record that
clone's revision separately. Keep private files out of Git.

## Build and verify

Check the UART, LiDAR, GPIO alias, video files and paths from the
[host setup](../docs/UGV02_SOP.md#3-install-docker-and-the-project). On an
existing installation first follow [the preservation steps](#before-replacing-a-container).
Run from the checkout on the Pi.

```bash
cd ~/ugv02-mapper/ugv_bot
docker compose config
docker compose build
docker compose up -d
docker compose ps
docker exec ugv_brain bash -lc 'source /opt/ros/jazzy/setup.bash && cd /root/ros2_ws && colcon build'
docker exec ugv_brain bash -lc 'source /root/ros2_ws/install/setup.bash && ros2 pkg prefix ugv_bringup && ros2 pkg prefix sllidar_ros2'
docker exec ugv_brain ls -l /dev/ttyAMA0 /dev/rplidar /dev/gpiochip4 /root/mediamtx /root/mediamtx.yml
```

A running container with `tail -f /dev/null` is normal. Use
`docker exec -it ugv_brain bash` for a sourced interactive shell. There
`rebuild` runs `colcon build` and sources the workspace. Use
`ugvsession drive` on the laptop when the operator is ready. Verify
[the installed stack](../docs/UGV02_SOP.md#5-build-and-verify), including
the IMU and both sonars. The image pins Blinka 8.69.0 and bno08x 1.3.1
with their support libraries. The November 2026 rebuild fetched Blinka
10.4, which required an unavailable `gpiod` module. After changing pinned package versions,
check the [GPIO initialisation order](../docs/system_documentation.md#101-blinka-vs-gpiozero-gpio-conflict)
and [verify both sonars and IMU data](../docs/hardware_guide.md#5-bring-up-and-test-procedure-per-component).
For the current source revision use the [normal package update](../docs/operations.md#7-updating-the-rover-software).

## Before replacing a container

Coordinate with other operators. End managed runs, disarm, verify standstill
and save any required GUI map. Stop the shared launch with `ugvsession stop`
and verify `launch: none`. Keep the container available for backup. Record
the deployed source revision, image, packages, camera settings and any
local driver revision. Protect backups of the full private directories
before any checkout replacement.

```bash
cd ~/ugv02-mapper/ugv_bot
stamp=$(date +%Y%m%d-%H%M%S)
backup="$HOME/ugv_brain_backup/$stamp"
mkdir -p "$backup/maps"
git rev-parse HEAD > "$backup/commit.txt"
docker inspect --format '{{.Image}}' ugv_brain > "$backup/image.txt"
docker image tag "$(cat "$backup/image.txt")" "ugv_bot:before-$stamp"
docker cp ugv_brain:/root/ros2_ws/maps/. "$backup/maps/"
docker exec ugv_brain dpkg-query -W > "$backup/debian-packages.txt"
docker exec ugv_brain python3 -m pip freeze > "$backup/python-packages.txt"
```

Check the backups before proceeding. Use the build procedure above for
image changes. If mounts change, verify `docker compose config` and
recreate the idle container, then build the ROS packages again. For an
image rollback, restore the matching source and Compose settings, retag
the recorded image with `docker image tag ugv_bot:before-STAMP ugv_bot:latest`
using the actual stamp, then use `docker compose up -d --no-build --force-recreate`.
Repeat the workspace build and checks without rebuilding the image.

## Troubleshooting

- **No LiDAR device.** Install [the scanner rule](99-rplidar.rules) and
  reload as in [host setup](../docs/UGV02_SOP.md#3-install-docker-and-the-project).
  Check the configured serial port against the resolved symlink.
- **Cannot open gpiochip.** The Pi 5 rule `/usr/lib/udev/rules.d/60-gpiochip4.rules` creates
  `/dev/gpiochip4` if the device does not already exist. A global udev
  change event can drop this alias. The image's gpiozero 2.0.1 expects
  chip 4 on this Pi.
  With the launch stopped use `sudo udevadm trigger --action=add --subsystem-match=gpio`
  on the Pi or reboot. Verify `/dev/gpiochip4` resolves to `gpiochip0`.
- **Package missing.** Inspect `docker compose config` and the contents of
  `/root/ros2_ws/src`. Build, then source `/root/ros2_ws/install/setup.bash`
  in the shell running ROS. Check that the Nav2 behaviour tree XML is in
  the source mount under `ugv_bringup/config/`.
- **No camera.** Verify both mounted files are regular files, check
  [deployed settings](../docs/operations.md#camera-server-settings) and use
  `ugvsession check` for orphaned helpers after a stopped launch.
- **Pre-flight fails.** Verify SSH key login, Docker access and available
  storage on the Pi. Inspect `docker compose ps` and `docker compose logs`.
  Use [operator troubleshooting](../docs/operations.md#10-troubleshooting)
  for launch-specific faults.
