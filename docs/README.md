# UGV02 Documentation — Start Here

Pick the row that matches what you are trying to do. Documents are listed in
the order you will usually need them.

| I want to… | Read |
|---|---|
| Choose a daily command for simulation, driving, viewing, status or shutdown | [Operator commands](operator_console.md#start-a-session) |
| Understand the whole system as it is **today** | [system_documentation.md](system_documentation.md) |
| Install the console, run the simulator, build the Python app or run its tests | [Console README](../laptop/ugv02-console/README.md) |
| Understand the shared controller, switch between manual and ROS modes or diagnose a stop | [drive_controller.md](drive_controller.md) |
| Adjust front sonar and front or rear LiDAR limits | [Stop distances](drive_controller.md#stop-distances) |
| Find drive limits, timeouts, battery settings or laptop video thresholds | [Configuration and protection](drive_controller.md#configuration-and-protection) |
| Drive with the Python GUI, recover from a pause or distinguish the 500 ms command and 1,000 ms video deadlines | [operator_console.md](operator_console.md) |
| Rename or delete a saved SLAM map | [Manage maps before starting a session](operator_console.md#rename-or-delete-a-saved-map) |
| See unexplored boundaries and suggested viewpoints while driving | [Frontier preview](operator_console.md#frontier-preview) |
| Let the Pi choose short Nav2 paths while you supervise | [Supervised exploration](operator_console.md#supervised-exploration) · [Path checks and limits](drive_controller.md#supervised-frontier-exploration) |
| Investigate **Command timed out** bursts or change the rover's access point | [Laptop and Pi timing log](operator_console.md#manual-control-timing) · [Pi Wi-Fi setup, verification and rollback](operations.md#pi-wi-fi-and-command-timeouts) |
| Check video lag, compare UDP and TCP or apply the Pi camera settings | [Camera indicators and stationary test](operator_console.md#camera-and-map) · [MediaMTX configuration](operations.md#camera-server-settings) |
| Diagnose drifting LiDAR points and slow position corrections on long drives | [SLAM performance and logs](operator_console.md#slam-performance) · [Mapping parameters](system_documentation.md#6-slam) |
| Print the daily commands, driving controls, mission handover and shutdown | [Driving reference (PDF)](UGV02-driving-reference.pdf) |
| Drive the rover / run a session / map / send goals | [operations.md](operations.md) |
| Set up a **new operator computer** (laptop, desktop) | [laptop_setup.md](laptop_setup.md) |
| Update an operator computer's copy of the repo (`git pull`) | [laptop_setup.md § Updating the workstation repo](laptop_setup.md#7-updating-the-workstation-repo) |
| Update the rover's software from a workstation | [operations.md § Updating the rover software](operations.md#7-updating-the-rover-software) |
| Rebuild the rover **from a blank SD card** | [UGV02_SOP.md](UGV02_SOP.md), then [system_documentation.md § Rebuild](system_documentation.md#9-rebuild-procedure-from-scratch) |
| Wire something / check a pin | [wiring_reference.md](wiring_reference.md) (authoritative) |
| Understand the hardware, power and what to improve in a v2 build | [hardware_guide.md](hardware_guide.md) |
| Tune a chassis, transfer a profile or restore UGV02 Original | [Hardware profiles](hardware_profiles.md) |
| Calibrate odometry | [calibration_reference.md](calibration_reference.md) |
| Take manual control, reposition and resume a mission without restarting SLAM | [Switch control](operator_console.md#switch-control-without-losing-the-map) |
| Execute and supervise a mission with Nav2 | [Managed missions](operator_console.md#run-a-managed-mission) |
| Create and simulate a mission, including radio loss | [Mission editor](operator_console.md#plan-and-test-a-mission) |
| Write or run a mission file | [mission_executor_reference.md](mission_executor_reference.md) |
| See what changed and why (lessons learned over time) | [development_history.md](development_history.md) |
| See what's next | [roadmap.md](roadmap.md) |
| Container details / Docker troubleshooting | [../ugv_bot/DOCKER_README.md](../ugv_bot/DOCKER_README.md) |
| Work on this project with an AI assistant | [../CLAUDE.md](../CLAUDE.md) |

## Status of each document

| Document | Status |
|---|---|
| system_documentation.md | **Current** (v3.0, Nov 2026). Operator console addendum in §11, Dec 2026. |
| UGV02_System_Documentation_v2.0.docx | Historical snapshot (Feb 2026). Superseded by system_documentation.md; kept for reference. |
| UGV02_SOP.md | Rebuild SOP written Jan 2026. Still the step-by-step for OS/Docker setup; sections superseded by newer docs are flagged at the top of the file. |
| wiring_reference.md | Current (rev 2.1). Authoritative for pins. |
| operator_console.md, laptop_setup.md, operations.md, development_history.md | December 2026 updates cover video freshness, SLAM performance and Pi Wi-Fi scans. |
| Console README and printable driving reference | Included with the source in December 2026. |
| hardware_guide.md, roadmap.md | Nov 2026. |
| calibration_reference.md, mission_executor_reference.md | December 2026 updates cover profile speeds, approach limits and calibration settings. |
| ugv02_node_graph_v5.svg | Architecture diagram (Feb 2026). Still accurate for node/topic flow. |

## Keeping the docs alive

When something changes, update the matching document **in the same commit**
and add a dated line to [development_history.md](development_history.md).
Before committing documentation, check that all relative links resolve:

```bash
cd <repo>
for md in README.md CLAUDE.md docs/*.md laptop/ugv02-console/*.md ugv_bot/*.md; do d=$(dirname "$md")
  grep -oE '\]\([^)#]+' "$md" | sed 's/^](//' | grep -vE '^(https?|mailto):' |
  while read -r l; do [ -e "$d/$l" ] || echo "BROKEN $md -> $l"; done; done
```
