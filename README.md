# UGV02 Geospatial Rover

UGV02 is a tracked rover for learning autonomous navigation and
measuring how well a map matches the ground. It combines wheel odometry,
an IMU and LiDAR to map indoor spaces. This is the first phase of a
15–20 year geospatial robotics project. Outdoor RTK GNSS is a future goal.

The Raspberry Pi 5 runs ROS 2 Jazzy, SLAM Toolbox, Nav2 and the motor
controller interface in Docker. The laptop console shows the camera, map
and sensors. An operator can drive manually, run a scripted mission or
let **Explore** choose survey viewpoints and return to the map origin.

**[Documentation index](docs/README.md)** · [System architecture](docs/system_documentation.md) · [Node diagram](docs/ugv02_node_graph_v5.svg) · [Open work](docs/roadmap.md)

![Offline UGV02 console showing the map, sample camera view, proximity sensors and controls](docs/console-previews/drive.png)

## Get started

[Set up the workstation](docs/laptop_setup.md) for Python 3.10+, PyQt6
and PyYAML. From the repository root, try the simulator without a rover.

```bash
./laptop/ugvsession sim
```

| Goal | Start here |
|---|---|
| Prepare a Pi or a new chassis | [Rebuild procedure](docs/UGV02_SOP.md) · [Wiring](docs/wiring_reference.md) · [Calibration](docs/calibration_reference.md) |
| Operate a rover | [Daily commands and controls](docs/operator_console.md#start-a-session) · [Printable card](docs/UGV02-driving-reference.pdf) |
| Map a space | [Start a map](docs/operator_console.md#choose-a-map) · [Explore](docs/operator_console.md#frontier-exploration) · [Save manually](docs/operator_console.md#save-and-finish) |
| Run a route | [Mission editor](docs/operator_console.md#plan-and-test-a-mission) · [Mission file format](docs/mission_executor_reference.md#command-reference) |
| Maintain the system | [Operations and troubleshooting](docs/operations.md) · [Offline tests](docs/drive_controller.md#offline-checks) · [Development history](docs/development_history.md) |

**Before live operation**, follow the [first drive checks](docs/operator_console.md#first-manual-drive).
An Independent run can keep moving after the laptop disconnects. Keep
the rover in sight and a physical means of stopping it within reach.

## Project

Daniel Nugroho, Geospatial Analyst and Independent Researcher.
[GNU General Public License v3.0](LICENSE).
