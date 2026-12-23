# UGV02 operator console

**Operator guide · 23 December 2026**

[Setup](laptop_setup.md#python-console-on-the-host) · [Printable driving reference](UGV02-driving-reference.pdf) · [Console source and tests](../laptop/ugv02-console/README.md)

Use **Monitor** to drive with the camera, map, proximity sensors and both battery readings in view. The quickest way to decide what to do after a stop is to read the shield beside **Disconnect**.

| Shield | What to do |
|---|---|
| **Drive armed** | Hold one direction key or drag the stick. Release to slow down. |
| **Armed · paused** | Release the control. Wait for **Drive armed**, then press or drag again. You do not need to click **Arm drive**. |
| **Drive locked** | Check the message under the stick and the space around the rover. Return to **Monitor**, click **Arm drive** and wait for **Drive armed**. |

**Space** or **Esc** requests a stop and disarms. The red **Stop motion** button requests a stop and keeps the drive armed. These are software controls. Keep the rover in sight and a physical means of cutting motor power within reach.

## Start a session

Switch on the Pi, then the chassis. Allow about a minute for the rover to join Wi-Fi. Run either GUI command from any directory in a workstation terminal. If `ugvsession` is unavailable, use `./laptop/ugvsession` from the repository root. Running the launcher without arguments opens the terminal tools.

| Goal | Command | What happens |
|---|---|---|
| Drive and map | `ugvsession gui drive` | Runs pre-flight, starts or joins a manual session and opens the console locked. |
| Observe a running launch | `ugvsession gui live` | Opens the camera and telemetry viewer. Leaves Docker and ROS unchanged. |
| Practise offline | `python3 laptop/ugv02-console/console.py` from the repository root | Opens the simulator with sample data. Mission previews are simulated. |

If using the [single-file app](../laptop/ugv02-console/README.md#build-the-single-file-app), run `python3 ugvconsole.pyz --live` in its directory to observe, or run `ugvsession check` followed by `python3 ugvconsole.pyz --drive` for manual control. Live use requires Python 3.10+, PyQt6, OpenSSH, FFmpeg with H.264 decoding and access to the rover. The GUI runs on the workstation host. ROS 2 Jazzy runs inside the rover's `ugv_brain` container.

The controller runs inside the installed rover package. Update both ends together. [Drive modes and safety checks](drive_controller.md) covers the onboard logic and ROS recovery.

### First manual drive

1. Check the chassis and Pi supplies. For a first test after changes, secure the chassis with the tracks off the ground. Check the area in front of and behind the rover.
2. In a workstation terminal, run `ugvsession status` to check SSH access and the current launch. Unlock the SSH agent locally if necessary.
3. If a standard ROS launch is active, use `ugvsession gui live` to observe it. To switch to manual mode, park, save any map you need, coordinate with other operators and run `ugvsession stop` first. Stopping the launch clears unsaved SLAM state.
4. Run `ugvsession gui drive`. Pre-flight starts the container if needed. Wait for live video, fresh safety readings and standstill. Focus **Monitor**, click **Arm drive** and wait for **Drive armed**. Arming alone requests zero motion.
5. Try a short **W** press. Check that the wheels ramp down on release. Test **Space** before driving on the ground.

Only one console can drive. Use `ugvsession gui live` for additional viewers. The [onboard controller](drive_controller.md) in manual mode rejects other ROS velocity commands, including Nav2 and missions. Quit other teleop publishers even if idle. For autonomous driving, finish the manual session and start the standard stack with `ugvsession --no-teleop`.

## Drive and stop

| Keys | Stick | Motion | Requested linear speed | Requested turn rate |
|---|---|---|---|---|
| W / S | Up / down | Forward / reverse | +0.30 / −0.30 m/s | 0 |
| A / D | Upper left / upper right | Forward arc left / right | +0.15 m/s | +0.10 / −0.10 rad/s |
| Q / E | Left / right | One-sided pivot left / right | 0 | +0.25 / −0.25 rad/s |

The bridge reads the installed teleop constants. The original 20 Hz motor loop ramps at 0.50 m/s² and 0.30 rad/s². It preserves the one-sided pivot to limit current draw. The numbers above are requests. Read **Measured linear** and **Measured turn** below the stick for odometry.

- **Release** immediately requests a zero target. The original ramp slows the wheels. Allow room for the rover to come to rest.
- **Stop motion** clears the current input and bypasses the normal ramp when the bridge receives the stop. Release the old control and give a fresh input once the pause clears.
- **Space or Esc** stops and locks, even with the map or camera expanded. Click the expand icon again to return to the normal view while staying armed.
- **Disconnect** ends this console's live connection and returns to the demo. Closing the window also releases control. Both leave the rover launch running.

### What disarms the drive

Within an active session, only four events require rearming.

1. Switching to another window, including chat, or minimising the console.
2. Opening **Sensors** or **Session**, including through a detail view.
3. An obstacle blocking the requested direction or a direction still in motion during ramp-down.
4. Pressing **Space** or **Esc**.

There is no idle disarm timer. Expanding the map or camera releases the current input and keeps the drive armed. A new console window or restarted bridge always starts locked.

### Clearance checks

Forward and arcs require front clearance. Reverse requires rear clearance. Pivots require both. A front or rear LiDAR reading below 0.35 m blocks that direction. Either front ultrasonic reading at or below 0.30 m blocks forward motion. The bridge also checks the corresponding safety flags. Missing or expired safety data pauses movement until fresh readings return.

On this rover, the Wi-Fi antenna commonly appears around **0.07 m on the right**. The side reading remains visible. It does not by itself block a drive direction. Check the actual surroundings before treating a close return as the antenna.

## Recover from a pause

Read the message under the stick first. **Session → Connection log** records the reason under **Control**. Opening **Session** itself disarms the drive. To resume without rearming after a brief interruption, stay on **Monitor**.

| Message or symptom | Meaning and action |
|---|---|
| **Command timed out** | The rover received no valid renewal by its 500 ms deadline. Release the control. Wait for recovery, then give a fresh input. A timeout alone does not identify the source of delay. |
| **Stale command** in an older log | Earlier builds could overwrite the cause of a stop with this message. The current bridge ignores expired movement requests and preserves the reason for the stop. |
| **Drive link delayed**, **Waiting for drive link** or **Drive link lost** | The GUI is waiting for control updates. It retries a dropped connection to the same bridge. If this persists, park and check SSH and `ugvsession status`. |
| **Waiting for camera** | Check the stream. Brief frame jitter leaves the drive armed. A failed stream pauses motion. The viewer retries automatically, or use **Retry camera**. |
| **Waiting for standstill** or a named sensor | Let the wheels stop. If the message persists, inspect **Sensors** and check that the named feed is updating. |
| **Front blocked** or **Rear blocked** | The drive is locked. Check the obstruction and clearance readings. Rear blockage prevents reverse and both pivots. Rearm only when you have a clear direction. |
| **Other velocity source** | Quit terminal teleop and cancel any mission or Nav2 goal. The controller in manual mode treats even an idle velocity publisher as a conflict. |
| **Low voltage** or **Throttled** in Rover health | Pi supply and clock warnings are advisory. They do not pause motion or require rearming. Check the Pi supply if they recur. |
| **Chassis battery low**, **Pi thermal limit** or **Waiting for Pi health** | Motion is paused. Park and check the chassis battery, Pi temperature or health feed as indicated. |
| **No manual socket** or missing `ugv_bringup.drive_relay` | Check `ugvsession status`. Save the map before stopping a different launch. [Update the Pi and rebuild](operations.md#7-updating-the-rover-software), then run `ugvsession gui drive`. |

The GUI normally renews control every 50 ms, including while idle. The **500 ms** clock starts when the rover issued the timestamp echoed by the last accepted command. It includes communication and processing in both directions. A delayed packet cannot extend its own deadline. The next motor tick at or after expiry commands zero. The **450 ms** check on local sensor readings is independent. A lost link can take time to detect, and physical stopping distance depends on the rover.

After a pause, the same focused console can recover once the fault clears and the bridge confirms standstill and neutral input. It never replays the previous direction. Switching windows during the outage still disarms. The terminal program `wasd_teleop` has its own 0.6 s keyboard timeout and different stop keys.

## Camera and map

The GUI reads the IMX296 feed at **320 × 240 and 15 fps** from `rtsp://ugv02.local:8554/cam` over TCP. The browser opened by `ugvsession` uses WebRTC at `http://ugv02.local:8889/cam`. The GUI keeps the newest complete frame and clears it after two seconds without decoded frames. A live indicator cannot tell you the age of the scene.

Use the map to follow SLAM pose and laser returns. The GUI displays the map while the launch runs. Save it separately before stopping or changing launches.

## Save and finish

1. Park, release the control, press **Space** and check that the wheels are stationary.
2. If you need the map, open a container shell from the workstation while SLAM is still running.

   ```bash
   ssh -t "${UGV_USER:-$USER}@${UGV_HOST:-ugv02.local}" docker exec -it ugv_brain bash
   ```

   In that shell, run `savemap` for the occupancy map and `savegraph` for the SLAM pose graph. Check both results. The aliases use fixed names under `/root/ros2_ws/maps/`. Back up previous files before reusing those names and copy saved maps out before recreating the container. Type `exit` to return to the workstation.
3. Close the GUI. To leave the current map running, stop here. To end the shared launch, confirm other users are finished, run `ugvsession stop` on the workstation and verify with `ugvsession status`. The Pi remains powered on. For a full power-down, follow the [shutdown procedure](operations.md#9-shut-down).
