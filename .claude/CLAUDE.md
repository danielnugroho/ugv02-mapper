# UGV02 maintainer instructions

Start at the [documentation index](../docs/README.md). The
[system reference](../docs/system_documentation.md) describes the Pi and ROS
graph. The [console README](../laptop/ugv02-console/README.md) covers the
workstation. Keep open work in the [roadmap](../docs/roadmap.md).

Update the relevant guide and [development history](../docs/development_history.md)
in the same commit as a behaviour change, fix or new hardware finding.
Keep procedures in the owning guide and link to them elsewhere.

The ROS package is [ugv_bringup](../ugv_bot/src/ugv_bringup/). Check
[hardware profiles](../docs/hardware_profiles.md) and [protection settings](../docs/drive_controller.md#configuration-and-protection)
before interpreting the defaults in `utils/constants.py`.

## Reaching the machines

- The Pi checkout at `~/ugv02-mapper` on `ugv02.local` is pull-only.
  Use [SSH and Jazzy on the workstation](../docs/laptop_setup.md) and
  [the Pi container](../ugv_bot/DOCKER_README.md). ROS uses domain 0.
  Never use a different ROS distribution to talk to the rover.
- Read-only inspection uses `laptop/ugvsession status`. Pre-flight
  (`check`) can start Docker and clean up camera helpers.
- The operator starts `ugvsession drive`. For monitoring, read only.
  Do not claim the shared control socket. Closing the console can leave
  Independent runs moving. Rejoin through the same launch to inspect them.
  See [Explore](../docs/operator_console.md#frontier-exploration).

## Working rules

1. **Verify before committing.** The owner wants changes checked against the
   live rover (or at least the code) before any commit, and every push
   reviewed for secrets. The repo is **public** (GPLv3).
2. **Never commit** Wi-Fi credentials or identifiers, MAC addresses,
   tokens, private email or location details, local notes, maps, logs or
   archives. Keep the MediaMTX binary and local Slamtec source out of Git.
3. Edit and test on the workstation. Publish and deploy when requested.
   Follow [the deployment steps](../docs/operations.md#7-updating-the-rover-software).
   Save maps and stop the launch before rebuilding. Leave launch and
   motion to the operator. Never edit the pull-only rover checkout in place.
4. Maintain one velocity owner. ROS sources include `/cmd_vel`, `/drive/mission`,
   `/drive/nav2` and `/drive/behavior`. Never compete with a managed run.
   No motion tests without a local operator. Run Jazzy smoke tests only in
   the [isolated environment](../docs/drive_controller.md#managed-mission-tests).
5. Check the [roadmap](../docs/roadmap.md). Task C concerns invalid odometry
   after chassis interruptions. Automatic map saving is separate. The Pi
   owns frontier selection, ordinary Nav2 `G` goals and the return to
   map origin. A successful return can still mean incomplete coverage.

## Preserve tested behaviour

- The drive controller enforces one-sided pivots. Keep Spin recovery
  disabled. Check for [invalid odometry](../docs/operations.md#chassis-interruption)
  after a chassis outage. Treat Pi and chassis power separately.
- With the EKF active, only it may publish `odom → base_link`. Preserve
  the [startup order](../docs/system_documentation.md#44-launch-files-and-startup-order)
  and the SLAM lifecycle transitions.
- Use the [wiring reference](../docs/wiring_reference.md) and scope udev
  triggers to the relevant subsystem. Preserve the [GPIO initialisation order](../docs/system_documentation.md#101-blinka-vs-gpiozero-gpio-conflict)
  and [pinned libraries](../ugv_bot/DOCKER_README.md#build-and-verify).
  Save the working image and package lists [before a rebuild](../ugv_bot/DOCKER_README.md#before-replacing-a-container).
  Verify the IMU and both sonars afterwards.
- Distinguish the [terminal teleop keys](../docs/operations.md#terminal-controls)
  from [mission abort keys](../docs/mission_executor_reference.md#stop-the-terminal-executor).
  Review [camera and RViz symptoms](../docs/operations.md#other-symptoms).
- Non-login SSH can omit `/usr/sbin` from `PATH`. Use absolute utility
  paths as in the [Wi-Fi procedure](../docs/operations.md#pi-wi-fi-and-command-timeouts).

## Checking your work

- Run [the three offline suites](../docs/drive_controller.md#offline-checks).
  Compare release settings with the code. When a locked session is available
  check the bridge, wheel feedback, `/scan`, `/scan_slam`, both front sonars,
  Nav2 lifecycle and the active profile. A node count cannot prove readiness.
- Check links including fragments, references to files and examples, and
  the [documentation index](../docs/README.md). Keep history dated.
