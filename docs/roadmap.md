# UGV02 Roadmap

Ordered by priority. Each item says where it stands and what "done" means, so
work can resume after a long break. Move finished items to
[development_history.md](development_history.md).

---

## Goal A — Operate the rover from any computer (in progress)

The rover must not depend on one particular laptop.

| Step | Status |
|---|---|
| Workstation setup documented ([laptop_setup.md](laptop_setup.md)) | Done (Ubuntu 26.04 laptop) |
| `ugvsession` launcher works on Ptyxis or GNOME Terminal | Done; GNOME Terminal path not yet tested |
| Second workstation (Ubuntu desktop) set up from the docs alone | **Next** |
| Multi-workstation rules (one launch, one driver) | Documented ([operations.md §8](operations.md#8-several-workstations)) |
| Optional: bootstrap script that performs laptop_setup.md steps 1–5 | Idea |
| Optional: non-Linux viewer (e.g. Foxglove via rosbridge/foxglove_bridge on the rover) | Idea |

Done when: a fresh Ubuntu machine reaches a working `ugvsession` by following
the docs, without help, and either machine can drive.

## Goal B — Update the rover's software from any computer (in progress)

| Step | Status |
|---|---|
| Rover runs from a git clone; update = push → `git pull` → `rebuild` | Done ([operations.md §7](operations.md#7-updating-the-rover-software)) |
| One command for it, e.g. `ugvsession update` (pull, rebuild, restart if running, report the commit) | **Next** |
| Commit identity + `gh auth` on each workstation so any of them can push | Per workstation |
| Container image rebuild procedure from a workstation (Dockerfile changes) | Documented; untested since Feb 2026 |
| ESP32 firmware: record current version, keep the binary + flashing procedure in the repo | **Open** — nothing recorded yet. First step: find the stock firmware name/version (Waveshare UGV02 wiki / a JSON info command) and the flashing method (USB to the ESP32) |
| Optional: OTA flashing of the ESP32 from the Pi (e.g. esptool over USB) | Idea, after the above |

Done when: from any workstation one command updates the rover software and
reports success; ESP32 firmware version is known and re-flashable from the docs.

## Goal C — Power reliability (hardware)

Pi 5 under-voltage under SLAM + Nav2 (4.68 V). See
[hardware_guide.md §3](hardware_guide.md#3-power-architecture) and §7.
Done when: `throttled=0x0` and 5 V rail ≥ 4.9 V through a 1 h Nav2 mission on battery.

## Goal D — Housekeeping

- Decide which WiFi interface to keep; disable the other (single LAN address).
- Fix `utilities/test_sensors.py` pins (26/19, 6/13) and `test_imu.py` I2C speed (100 kHz).
- Persist maps outside the container (mount a host `maps/` directory in
  `docker-compose.yaml`).
- Add `restart: unless-stopped` to the container (and decide whether the
  SLAM launch should auto-start).
- Remove or document the older `ugv_core.launch.py` and `odometry_mover.py`.
- Delete `~/ugv_bot.pre-git` on the rover once confident.
- Comment in `serial_bridge.py` header says accel limits 1.5/3.0; constants are 0.5/0.3.
- Stop core dumps filling the SD card: add `ulimits: core: 0` to
  `docker-compose.yaml` and/or find why nodes miss the 5 s SIGINT deadline
  (system_documentation §10.19).
- After a few weeks on the Nov 2026 image without problems, remove the
  rollback image (`docker rmi ugv_bot:2026-02`, frees ~5.6 GB; disk was 75 %
  full after the rebuild) and old build cache (`docker builder prune`).
- **SLAM A/B test**: map the same room with `slam_precise_motion_check:=false`
  and `:=true`, compare corners/wall straightness, then set the default in
  `ugv_slam_launch.py` (and pass it from `ugvsession` if needed).

## Goal E — Capability (from the v1.0 plans)

- Rewrite `mission_executor` cleanly (Feb 2026 plan).
- Frontier exploration — [manual preview](operator_console.md#frontier-preview)
  tested while driving. [Explore](operator_console.md#frontier-exploration)
  uses ordinary `G` goals in Supervised and Independent modes. Field-test
  link loss, alternative destinations, return to map origin and coverage
  reporting across layouts.
- Better recovery in narrow corridors (arc-backup instead of straight backup).
- [Onboard arbitration](drive_controller.md) stops on conflict and supports
  [manual takeover](operator_console.md#switch-control-without-losing-the-map) during missions and exploration.
- RTK GNSS: mount antenna above the LiDAR plane, enable `gps_link` in the URDF,
  second EKF (map frame) + `navsat_transform`.
- v2 hardware build ([hardware_guide.md §7](hardware_guide.md#7-recommendations-for-a-more-mature-v2-build)).
