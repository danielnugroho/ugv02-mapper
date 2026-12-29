# Hardware profiles

[Documentation index](README.md) · [Select a profile](#use-a-profile-on-a-rover) · [Original settings](#what-the-profile-controls)

Use **Hardware** to keep separate tuning for each differential-drive chassis.
Each Pi has its own library and launch selection. The laptop has a separate
simulation library. Installing the console or connecting to a rover never
copies the laptop's selection to a Pi.

## Try a chassis in simulation

1. Run `ugvsession sim` and open **Hardware**. Select **UGV02 Original** and
   click **Duplicate**. Give the copy a unique name. **New** always starts
   with the original values.
2. Enter measured values in **Chassis**, then review **Drive**, **Missions**
   and **Nav2**. Hover over a field to see its units, range and original
   value. The graph shows nominal command ramps from rest. Actual wheel
   response depends on timing, load, traction and the motor driver.
3. Click **Save profile**, then **Use in simulation**. Try the stick and the
   **Missions** preview. The preview uses the profile for nominal motion,
   timing and sample floor clearance. It cannot predict current draw,
   stopping distance, floor slip or the path Nav2 will actually choose.
4. Use **Export…** to take a copy to a second console or rover. **Import…**
   opens a draft. Choose a new name if that name already exists.

**Revert** discards your edits. **Restore original values** fills a custom
profile with the original numbers and keeps its name. Save the changes
separately. The built-in **UGV02 Original** is always read-only.

## Use a profile on a rover

1. Park the rover. Use `ugvsession drive` for the usual Pi. For another Pi
   with the same installation and a trusted SSH host, use the same host
   for every command in that terminal, for example
   `export UGV_HOST=rover2.local`. Check the host shown beside **Hardware
   profiles**. Use `unset UGV_HOST` to return to the default.
2. Finish or abort any mission or Explore run before editing. Entering **Hardware** disarms
   manual drive. The tab is read-only during an active or paused mission,
   during a handover, or without a confirmed controller and library.
   `ugvsession live` only lets you inspect and export profiles.
3. **Import…** a draft or **Duplicate** a profile, review the numbers and
   click **Save profile**. The library is now on that Pi. Saving leaves both
   **Running** and **Next launch** unchanged.
4. Select the saved entry, click **Set for next launch** and confirm the
   host and profile. Verify **Next launch**. If the connection drops,
   **Refresh** to check what the Pi accepted. A newer saved copy with the
   same name still requires explicit selection.
5. Save the SLAM map if needed. Close the console, run `ugvsession stop`,
   then `ugvsession drive`. Stopping clears the unsaved map for everyone.
   Reopening the GUI alone reattaches to the existing launch.
6. Verify **Running** and **Drive locked** before testing. To roll back,
   select **UGV02 Original**, choose **Set for next launch**, then repeat
   the restart and verification. Use the original only on compatible hardware.

Keep motor power isolated during setup of a new chassis. Verify the drive
protocol, motor polarity, encoder direction, clearances, sensor mounting
and physical cutoff before a supervised test. Use the
[operator checks](operator_console.md#start-a-session). The input ranges
catch data errors. They cannot establish that a setting is safe for a motor,
battery or chassis. Different drivetrains, sensor positions, electrical
limits or controllers may also require changes to firmware, transforms,
obstacle protection and the robot description.

## What the profile controls

| Section | UGV02 Original and scope |
|---|---|
| Drive | Manual forward and reverse 0.30 m/s, arcs 0.15 m/s with a 0.10 m/s wheel offset, pivot input 0.25 m/s. Shared linear and steering ramps 0.50 and 0.30 m/s². |
| Missions | `D` uses the matching forward or reverse speed. Approach at most 0.10 m/s over the last 0.15 m, tolerance 0.03 m. `T` uses the normal arc, then 0.05 ± 0.03 m/s inside 90°, tolerance 1.5°. Settle 0.25 s, relative command limit 60 s. |
| Chassis | Wheel separation 0.175 m, encoder scale 0.01003 m/count, physical radius 0.18 m. Choose a radius that covers the complete chassis. Launch adds the clearance margin. |
| Nav2 | `G` steering gain 2.0, cruise 0.30 m/s, minimum approach 0.15 m/s over 0.80 m, lookahead 3 s bounded to 0.25–1.50 m, goal tolerance 0.25 m. |
| Protection | Read-only reference. The [onboard controller](drive_controller.md) retains the 500 ms command lease, sensor checks, directional stops, one-sided pivots and chassis battery cutoff. Pi voltage warnings remain advisory. Mission policies stay with each plan. Explore has a separate per-run radio choice. |

Profile speeds are requests. [Track protection](drive_controller.md#track-protection)
limits the final output to 0.25 m/s per side by default. Nominal profile
previews do not model these limits or predict stalls.

The bridge treats the manual and `T` steering input as a wheel speed offset.
For `G` it first converts yaw rate using wheel separation and steering gain.
See [mission speed ceilings](mission_executor_reference.md#command-reference)
for how the editor and both executors apply `S` to straight drives.

## Explore and the active profile

Both Nav2 costmaps and Explore use the larger of the configured minimum
and the profile's physical radius plus the body margin. UGV02 Original
uses 23 cm (18 cm + 5 cm). Enter the physical radius only. Tight departures
and forward paths after a backtrack cap cruise at 0.20 m/s, subject to
the profile's forward and cruise limits. Standalone clearance
moves use the lower of the slow drive speed and the limit for the requested
direction (0.10 m/s on the original). [Backtracking](drive_controller.md#backtracking)
also caps reverse speed at 0.10 m/s and uses its own 3 cm position
tolerance. The separate Nav2 recovery tree inside an ordinary `G`
requests backups at 0.15 m/s. The profile radius also contributes to
[viewpoint clearance](drive_controller.md#frontier-exploration). Viewpoint spacing and [stop distances](drive_controller.md#stop-distances)
are shared rover settings outside the profile.

## Storage and launch behaviour

The [protected calibration](../ugv_bot/src/ugv_bringup/ugv_bringup/ugv02_original.yaml)
and [schema](../ugv_bot/src/ugv_bringup/ugv_bringup/hardware_profile.py)
are shared by the console and rover. Each export is one complete versioned
profile in the JSON subset of YAML 1.2. Unknown fields, invalid ranges and
inconsistent combinations are rejected. A library supports 64 custom profiles.

- Local simulation uses `$XDG_CONFIG_HOME/ugv02/hardware`, normally
  `~/.config/ugv02/hardware`.
- The Pi stores its private files in `/root/ros2_ws/src/.ugv02-profiles`
  inside `ugv_brain`, backed by `ugv_bot/src/.ugv02-profiles` on the host.
  Git ignores this directory. Export backups before replacing a checkout.
- `selected.yaml` holds a complete snapshot. A missing selection uses
  **UGV02 Original**. An invalid selection prevents a new launch.
  With motor power isolated and the launch stopped, an administrator can
  move a damaged selection aside, keep it for diagnosis and verify the
  original before importing a known good backup.
- SLAM, EKF, core and core with LiDAR read the selection once. The profile
  overrides matching bridge calibration in `rover_params.yaml` and, for
  SLAM, matching navigation values in `nav2_params.yaml`. Core launches
  publish the odometry transform from the bridge. EKF and SLAM use the
  filter. All four read [onboard protection](drive_controller.md#configuration-and-protection)
  and heading settings from the rover file. The bridge reports its active snapshot while running. Manual
  and mission control share it across handovers. Profile changes require
  a fresh launch but no source edits or rebuild.
- External publishers and tools running on another machine
  do not automatically inherit the Pi's profile.
