# UGV02 documentation

[Project overview](../README.md) · [Daily commands](operator_console.md#start-a-session) · [Troubleshooting](operations.md#10-troubleshooting) · [Roadmap](roadmap.md)

For a working rover, begin with the **operator guide**. For a new build,
set up the **Pi** and **workstation** separately. Each guide below owns
one part of the system.

## Operating the rover

| Guide | Use it for |
|---|---|
| [Operator guide](operator_console.md) | [Manual control](operator_console.md#drive-and-stop), [pause recovery](operator_console.md#recover-from-a-pause), [maps](operator_console.md#choose-a-map), [Explore](operator_console.md#frontier-exploration), [managed missions](operator_console.md#run-a-managed-mission) and [saving](operator_console.md#save-and-finish) |
| [Operations](operations.md) | [Power](operations.md#1-power-up), [terminal sessions](operations.md#standard-terminal-session), [map storage and backup](operations.md#4-mapping-slam), [Pi updates](operations.md#7-updating-the-rover-software) and [shutdown](operations.md#9-shut-down) |
| [Mission files](mission_executor_reference.md) | [Command syntax](mission_executor_reference.md#command-reference), [examples](mission_executor_reference.md#mission-file-location) and the [terminal executor](mission_executor_reference.md#how-to-run) |

## Setup and hardware

| Guide | Use it for |
|---|---|
| [Workstation setup](laptop_setup.md) | [Console installation](laptop_setup.md#python-console-on-the-host), SSH, optional Jazzy terminal tools and [workstation updates](laptop_setup.md#7-updating-the-workstation-repo) |
| [Pi rebuild procedure](UGV02_SOP.md) | Preserve the installation, prepare a replacement card, restore services and check the first launch |
| [Container guide](../ugv_bot/DOCKER_README.md) | Mounts, [Docker build](../ugv_bot/DOCKER_README.md#build-and-verify), [backup and rollback](../ugv_bot/DOCKER_README.md#before-replacing-a-container) |
| [Hardware](hardware_guide.md) | Parts, physical layout, power measurements and [individual component checks](hardware_guide.md#5-bring-up-and-test-procedure-per-component) |
| [Wiring](wiring_reference.md) | Pi header pins, GPIO numbers, bus connections and supply voltages |
| [Calibration](calibration_reference.md) | Measure encoder scale, run straight and square tests and interpret closure errors |
| [Hardware profiles](hardware_profiles.md) | [Original settings](hardware_profiles.md#what-the-profile-controls), selecting a chassis, transfers and rollback |

## Engineering and maintenance

| Guide | Use it for |
|---|---|
| [System architecture](system_documentation.md) | [Node diagram](ugv02_node_graph_v5.svg), data paths, frames, [SLAM](system_documentation.md#6-slam), Nav2 and [topics](system_documentation.md#8-ros-2-topic-reference) |
| [Drive controller](drive_controller.md) | [Configuration](drive_controller.md#configuration-and-protection), [stop distances](drive_controller.md#stop-distances), [Explore decisions](drive_controller.md#frontier-exploration), [backtracking](drive_controller.md#backtracking), [clearance diagnostics](drive_controller.md#clearance-diagnostics), command ownership and [tests](drive_controller.md#offline-checks) |
| [Console development](../laptop/ugv02-console/README.md) | Simulator, telemetry, timing fields, video decoding, [packaging](../laptop/ugv02-console/README.md#build-the-single-file-app) and source files |
| [Field results, 29 December](development_history.md#2026-12-29--chassis-power-and-navigation-field-results) | Tested build, chassis power, [navigation clearances](drive_controller.md#navigation-clearances), the 23 cm rollback and remaining uncertainties |
| [Development history](development_history.md) | Dated changes, measurements and [earlier Explore trials](development_history.md#2026-12-28--clearance-recovery-and-standstill) |
| [Roadmap](roadmap.md) | The shared task list, including [chassis odometry](roadmap.md#task-c--chassis-odometry), [automatic saving](roadmap.md#automatic-map-saving) and [field checks](roadmap.md#explore-validation) |
| [Assistant instructions](../.claude/CLAUDE.md) | Maintainer workflow, deployment precautions and privacy |

## Common problems

- **Command timed out** in periodic bursts. Compare the [control timing log](operator_console.md#manual-control-timing)
  with the [Pi Wi-Fi scan diagnosis, fix and rollback](operations.md#pi-wi-fi-and-command-timeouts).
- **Chassis stopped or the pose jumped.** Distinguish a [suspected track stall](drive_controller.md#track-protection) from a [chassis interruption](operations.md#chassis-interruption).
- **Video lags or scan points drift.** Check [camera timing](operator_console.md#check-camera-delay-while-parked),
  [camera server settings](operations.md#camera-server-settings) and [SLAM performance](operator_console.md#slam-performance).
- **A saved map needs a new name or removal.** Use the [map picker](operator_console.md#rename-or-delete-a-saved-map).

## Printable references

The [driving card (PDF)](UGV02-driving-reference.pdf) and
[system overview (Word)](UGV02_System_Documentation.docx) are portable
summaries. Use the linked Markdown guides for current procedures and settings.

## Maintaining these guides

Update the guide responsible for a procedure and link other pages to its
heading. Record completed work and dated results in the history. Keep open
tasks on the roadmap and private session notes outside Git. Refresh affected
examples, diagrams, screenshots and print copies when behaviour changes.
Check links, commands and settings against the same software revision.
