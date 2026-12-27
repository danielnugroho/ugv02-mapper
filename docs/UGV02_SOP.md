# Rebuild UGV02 from a blank Pi

[Documentation index](README.md) · [Preserve the installation](#1-preserve-the-installation) · [First launch](#5-build-and-verify)

For the Raspberry Pi 5, Raspberry Pi OS Lite 64-bit (Debian trixie) and
ROS 2 Jazzy in `ugv_brain`. Reviewed 28 December 2026 against the checked-in
configuration. For a working rover use [daily operations](operations.md) or
[update the onboard package](operations.md#7-updating-the-rover-software).

## 1. Preserve the installation

Before replacing storage, park, finish all motion, disarm and save any
required map. Verify standstill locally. A disconnected Independent run can
still move. Coordinate with other users and follow [shutdown](operations.md#9-shut-down)
before removing storage.

Keep a restorable image or separate private copies of these items.

- `~/ugv02-mapper/ugv_bot/src/.ugv02-maps/` with each complete snapshot
  and `.ugv02-profiles/` including `selected.yaml`. Both are ignored by Git.
- Any terminal exports copied out of `ugv_brain:/root/ros2_ws/maps/`.
- `~/videolink/mediamtx`, its configuration, local Wi-Fi settings, SSH setup,
  package versions and any local LiDAR source revision. Record the deployed
  Git commit and active profile. Do not publish the backup.

## 2. Prepare the hardware and host

1. Disconnect power before wiring. Follow the [pin tables](wiring_reference.md).
   Check the crossed chassis UART and common ground, I2C bus, camera cable,
   USB LiDAR and **3.3 V** sonar supply. Keep the chassis off during setup.
2. Use Raspberry Pi Imager to write the OS to the intended new card. Configure
   hostname `ugv02`, the operator account, SSH key and network. Use Ethernet
   or the onboard radio for setup. Preserve a local way to log in when
   changing networking. Verify the SSH host key before trusting a reimage.
3. On the Pi, update the OS and install the host tools.

```bash
sudo apt update
sudo apt full-upgrade
sudo apt install git chrony i2c-tools iw wpasupplicant avahi-daemon
sudo raspi-config
```

In the interface settings, disable the serial login shell, enable the
serial hardware and I2C. Check `/boot/firmware/config.txt` in the applicable
`[all]` section. Reconcile existing entries so these settings take effect once.

```ini
dtparam=uart0=on
dtparam=i2c_arm=on
dtparam=i2c_arm_baudrate=100000
```

Reboot, reconnect and check the devices and time. The BNO085 and INA219
share bus 1 at 100 kHz. Check the [hardware guide](hardware_guide.md#5-bring-up-and-test-procedure-per-component)
if a device is absent. Run bus probes only while no drivers are using the bus.

```bash
ls -l /dev/ttyAMA0 /dev/i2c-1 /dev/gpiochip4
sudo i2cdetect -y 1
rpicam-hello --list-cameras
chronyc tracking
timedatectl status
```

Expect addresses `41` and `4a`, the IMX296 and a synchronised clock. Restore
[the single-access-point Wi-Fi settings](operations.md#restore-after-a-pi-reimage)
only when the original network arrangement still applies. Verify time on
the workstation too. Keep internal Wi-Fi enabled for that configuration.

## 3. Install Docker and the project

Use the [Docker Engine instructions for Debian](https://docs.docker.com/engine/install/debian/)
for the Pi's architecture and release. Install Engine, the CLI, containerd,
Buildx and the Compose plugin. The launcher requires the SSH account to run
Docker without a password. Grant Docker access only to the trusted operator
account, which gains host-level administrative control. Reconnect after any
group membership change. Verify access in that account.

```bash
docker version
docker compose version
git clone https://github.com/danielnugroho/ugv02-mapper.git ~/ugv02-mapper
cd ~/ugv02-mapper
git status -sb
git rev-parse HEAD
sudo cp ugv_bot/99-rplidar.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add --subsystem-match=tty
ls -l /dev/rplidar /dev/ttyUSB0 /dev/gpiochip4
readlink -f /dev/rplidar
```

**Scope the udev trigger.** A global trigger can remove the Pi GPIO alias.
The device rule identifies a CP210x USB adapter. Check that `/dev/rplidar`
and the configured `/dev/ttyUSB0` point to the intended scanner. If device
numbering differs, resolve the port in the [rover configuration](../ugv_bot/src/ugv_bringup/config/rover_params.yaml)
before building. Compose also requires `/dev/rplidar` to exist.

## 4. Restore video and storage

Restore the known working Linux ARM64 MediaMTX executable and configuration
to `~/videolink/` on the Pi. The binary is excluded from Git. For a fresh
installation, obtain the matching ARM64 release from
[MediaMTX releases](https://github.com/bluenviron/mediamtx/releases) and
verify it before installing. The recorded version was 1.9.3. Start with the
[repository configuration](../videolink/mediamtx.yml) on a new host. Preserve
any site-specific settings on an existing host.

```bash
mkdir -p ~/videolink
# After placing the verified binary in ~/videolink/mediamtx
chmod u+x ~/videolink/mediamtx
cp -n ~/ugv02-mapper/videolink/mediamtx.yml ~/videolink/mediamtx.yml
test -x ~/videolink/mediamtx && test -f ~/videolink/mediamtx.yml
```

Inspect the two absolute camera paths in [Compose](../ugv_bot/docker-compose.yaml).
Both must name real files on this Pi before container creation. Adjust the
host paths for a different account using a local Compose override. Keep the
container destinations `/root/mediamtx` and `/root/mediamtx.yml`. Check
`/etc/timezone` and `/etc/localtime` mounts as well.

Restore backed-up private map and profile directories to the same locations
under `ugv_bot/src/`, preserving names, permissions and complete contents.
Check that the selected profile belongs to this chassis before any motion.

## 5. Build and verify

Follow the [container build](../ugv_bot/DOCKER_README.md#build-and-verify)
from the Pi checkout. Verify the installed ROS package prefixes. Prepare
the [workstation](laptop_setup.md) and confirm that `ugvsession status` can
reach the Pi. The idle container by itself does not start a ROS launch.

1. With the tracks safely supported clear of the ground, power the chassis
   and start `ugvsession drive` from the workstation. Choose **New map** for
   a fresh check. Keep drive locked. Wait for IMU, SLAM and Nav2 startup.
2. Confirm **Hardware → Running** matches the chassis. Use the
   [component checks](hardware_guide.md#5-bring-up-and-test-procedure-per-component)
   to verify wheel feedback, voltage, sonar, LiDAR, IMU and camera.
   Resolve missing data, abnormal pose or power warnings before proceeding.
3. In a sourced container shell, verify a single bridge, active navigation,
   both scan streams and a fresh grid.

   ```bash
   ros2 node list
   ros2 lifecycle get /bt_navigator
   ros2 topic echo /scan --once --field range_min
   ros2 topic echo /scan_slam --once --field range_min
   ros2 param get /slam_scan_filter min_range
   ros2 topic echo /map --once --field info.resolution
   ```

   The two scans report the same sensor `range_min`. The filter's `min_range`
   is 0.12 m. It [masks individual returns](drive_controller.md#stop-distances)
   in the SLAM copy. Safety nodes still use `/scan`.
4. Follow the [first drive checks](operator_console.md#first-manual-drive)
   under local supervision. Confirm short manual movements and stopping
   before a floor trial. Verify the actual pose against the surroundings
   before sending goals. Recheck [camera timing](operator_console.md#check-camera-delay-while-parked).
5. Test a manual snapshot and verify it appears at the next launch.
   [Save before stopping](operator_console.md#save-and-finish). Record the
   working versions for recovery. Use [troubleshooting](operations.md#10-troubleshooting)
   for any failed checks.
