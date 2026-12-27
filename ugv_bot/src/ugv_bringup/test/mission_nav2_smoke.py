"""Closed loop test with real Jazzy Nav2 servers in a disposable offline container.

This only uses synthetic map/TF/odometry, simulated sensors and an in-memory
serial link. Never run it on a ROS network or the rover.
"""
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time
from types import SimpleNamespace as NS
from unittest.mock import patch


def main():
    if (set(os.listdir('/sys/class/net')) != {'lo'} or Path('/dev/ttyAMA0').exists()
            or os.getenv('UGV_ISOLATED_TEST') != '1'):
        raise SystemExit('Use a disposable container with --network none and no rover devices')
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry, OccupancyGrid, Path as NavPath
    from launch import LaunchContext
    from nav2_common.launch import RewrittenYaml
    from sensor_msgs.msg import LaserScan
    from tf2_ros import TransformBroadcaster
    from ugv_bringup.mission_transport import SOCKET
    from ugv_bringup.frontiers import SETTINGS
    from ugv_bringup.profile_store import launch_settings
    from ugv_bringup.utils.constants import HARDWARE
    from ugv_bringup.utils.math_helpers import euler_to_quaternion

    frames = []
    uart = NS(in_waiting=0, write=frames.append, close=lambda: None)
    with patch.dict(sys.modules, serial=NS(Serial=lambda *a, **kw: uart, SerialException=OSError)):
        from ugv_bringup import serial_bridge
    handover = '--handover' in sys.argv
    lose_link = '--explore-link' in sys.argv
    block_exit = '--explore-exit' in sys.argv
    block_front = '--explore-front' in sys.argv
    block_rear = '--explore-rear' in sys.argv
    interrupt = '--explore-takeover' in sys.argv
    correction = '--explore-correction' in sys.argv
    clearance = '--explore-clearance' in sys.argv
    reverse = '--explore-reverse' in sys.argv
    corridor = '--explore-corridor' in sys.argv
    bend = '--explore-bend' in sys.argv
    block_strip = '--explore-blocked-strip' in sys.argv
    explore_recovery = '--explore-recovery' in sys.argv or block_strip
    turn = '--explore-turn' in sys.argv
    turnaround = '--explore-turnaround' in sys.argv
    clipped = '--explore-start' in sys.argv
    snapped = '--explore-snapped' in sys.argv
    partial = '--explore-partial' in sys.argv
    drift = '--explore-replan' in sys.argv
    survey = any(arg.startswith('--explore') for arg in sys.argv)
    requested_mission = requested_explore = requested_stage = False
    blocked_backup = '--blocked-backup' in sys.argv
    recovery = '--recovery' in sys.argv or blocked_backup or explore_recovery
    # Use a straight leg for manual takeover and automatic recovery.
    goal = .9 if handover or recovery else 3.3
    rclpy.init(args=['--ros-args','--params-file','config/rover_params.yaml','-p','drive_mode:=manual','-p','publish_tf:=false'])
    power = NS(sample=(0., None), stop=threading.Event())
    with patch.object(serial_bridge, 'PowerMonitor', return_value=power):
        bridge = serial_bridge.UGVSerialBridge()
    sim = Node('synthetic_floor')
    executor = SingleThreadedExecutor()
    executor.add_node(sim)
    executor.add_node(bridge)
    transform = TransformBroadcaster(sim)
    odom = sim.create_publisher(Odometry, '/odometry/filtered', 1)
    wheel_odom = sim.create_publisher(Odometry, '/odom', 1)
    scans = sim.create_publisher(LaserScan, '/scan', 1)
    grid = sim.create_publisher(OccupancyGrid, '/map', QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    paths = []
    sim.create_subscription(NavPath, '/plan', paths.append, 1)
    floor = OccupancyGrid()
    floor.header.frame_id = 'map'
    floor.header.stamp = sim.get_clock().now().to_msg()
    floor.info.resolution = .05
    floor.info.width = floor.info.height = 160
    floor.info.origin.position.x = floor.info.origin.position.y = -4.
    floor.info.origin.orientation.w = 1.
    floor.data = [100 if 109 <= i <= 114 and 76 <= j <= 80 else 0
                  for j in range(160) for i in range(160)]
    if not survey:
        grid.publish(floor)
    scan = LaserScan()
    scan.header.frame_id = 'base_link'
    scan.angle_min, scan.angle_max, scan.angle_increment = -math.pi, math.pi, math.pi/180
    scan.range_min, scan.range_max = .1, 10.
    scan.ranges = [9.]*361
    if blocked_backup:
        # A rear wall outside the LiDAR stop distance but inside the backup path.
        for i in range(22):
            scan.ranges[i] = scan.ranges[360-i] = .23
    processes = []
    _, nav, _ = launch_settings(HARDWARE)
    params = RewrittenYaml(source_file='config/nav2_params.yaml', param_rewrites=nav,
                           convert_types=True).perform(LaunchContext())
    for package, name, topic in [
            ('controller','controller_server','nav2'), ('planner','planner_server',''),
            ('behaviors','behavior_server','behavior'), ('bt_navigator','bt_navigator',''),
            ('waypoint_follower','waypoint_follower',''), ('lifecycle_manager','lifecycle_manager','')]:
        args = [f'/opt/ros/jazzy/lib/nav2_{package}/{name}', '--ros-args',
                '--params-file', params, '--log-level','warn']
        if topic:
            args += ['-r', 'cmd_vel:=drive/'+topic]
        if name == 'lifecycle_manager':
            args += ['-r', '__node:=lifecycle_manager_navigation']
        processes.append(subprocess.Popen(args))
    peer = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    peer.connect(str(SOCKET))
    peer.send(json.dumps(dict(version=2, action='hello', owner='b'*32, resume=False)).encode())
    peer.setblocking(False)
    x = y = 0.
    map_shift = 0.
    yaw = .25 if reverse else 0.  # Even off-axis, the backup must stay straight.
    if clearance:
        # Reproduce the angle and sub-cell offsets at the apartment stop.
        yaw = .481
        floor.info.origin.position.x, floor.info.origin.position.y = -4.0184, -3.99625
    if corridor:
        yaw = math.pi/4
    if turn:
        yaw = math.radians(152)  # The initial turn Explore declined in the apartment.
    if turnaround:
        yaw = math.radians(177)
    if clipped:
        floor.info.origin.position.x, floor.info.origin.position.y = -3.999, -4.01
    if snapped:
        # Smac's start rounds across the x grid line into a clipped cell.
        floor.info.origin.position.x, floor.info.origin.position.y = -4.024, -4.015
    checked_start = False
    rear_trigger = SETTINGS.backup_command_distance/2 if reverse else .25
    peak_error = 0.
    last = start = time.monotonic()
    seen, previous, path_offset = set(), '', 0.
    directions = []
    takeover_x = returned_x = None
    last_grid = lost = 0.
    resumed = False
    revealed = False
    shifted = None
    backup_start = None
    backup_end = None
    new_paths = 0
    recovery_stop = backup_stop = None
    try:
        while time.monotonic()-start < 43.:
            now = time.monotonic()
            dt, last = now-last, now
            power.sample = (now, 0)
            cmd = json.loads(frames[-1]) if frames else dict(L=0., R=0.)
            # Decode the actual wheel commands using the odometry geometry.
            # Dividing the differential by two would hide a yaw-unit error.
            v, w = (cmd['R']+cmd['L'])/2, (cmd['R']-cmd['L'])/bridge.wheel_base
            if reverse:
                assert -SETTINGS.reverse_limit(HARDWARE) - .001 <= v <= 0., (cmd, x, yaw)
                assert max(cmd['L'], cmd['R']) <= 0., cmd
            if survey and v < 0:
                assert (reverse or explore_recovery or clearance) and not block_strip
                assert w == 0 and v >= -SETTINGS.reverse_limit(HARDWARE) - .001, cmd
                assert bridge.mission.kind == 'backup'
                assert bridge.mission.supervisor.survey.reverse
                if backup_start is None:
                    backup_start = (x, y)
                backup_end = (x, y)
            if survey:
                assert cmd['L'] * cmd['R'] >= 0., cmd
            if recovery:
                assert v or not w, 'Expected both tracks stopped between changes of direction'
                direction = 1 if v > 0 else -1 if v < 0 else 0
                if not directions or directions[-1] != direction:
                    directions.append(direction)
            x, y = x+v*math.cos(yaw)*dt, y+v*math.sin(yaw)*dt
            yaw += w*dt
            supervisor = bridge.mission.supervisor
            g = bridge.gate
            if (explore_recovery or clearance) and supervisor.survey:
                run = supervisor.survey
                if (run.backup_requested or run.ahead_stops == 2) and not g.armed and not v and not w:
                    recovery_stop = recovery_stop or now
                if run.reverse and v:
                    assert recovery_stop and bridge.mission.explorer.latest[0] >= run.since > recovery_stop
                    if clearance:
                        assert run.replans == 1 and yaw == .481 and not backup_stop
                        assert not bridge.mission.explorer.latest[1].segment_clear(*run.leg)
                if backup_end and not g.armed and not v and not w:
                    backup_stop = backup_stop or now
                if backup_end and v > 0:
                    assert backup_stop and bridge.mission.explorer.latest[0] >= run.since > backup_stop
            if correction and x > .30:
                map_shift = -.12  # Wheel odometry is 12 cm ahead of the SLAM pose.
            if drift and supervisor.survey and supervisor.nav_sent and v > .08 and not shifted:
                shifted = supervisor.survey.started
                y += .25  # A new route is needed, without cancelling the goal.
            if (turn or turnaround) and supervisor.nav_sent and supervisor.survey:
                peak_error = max(peak_error, abs(y))
            if g.key:
                seen.add(g.owner)
            for k, val in dict(chassis=12., moving=bool(v or w), laser_front=True,
                               laser_rear=not (block_rear and abs(x) >= rear_trigger),
                               sonar_front=not (block_front and x >= .25), front=3., rear=3.,
                               left_sonar=3., right_sonar=3.).items():
                g.sample(k, val, now)
            stamp = sim.get_clock().now().to_msg()
            if survey and now-last_grid > 1.:
                last_grid = now
                floor.header.stamp = stamp
                # Reveal a second opening, then finish the map. For the exit
                # test, close a door behind the rover while following the path.
                if turnaround:
                    # Only one frontier, almost straight behind the rover.
                    floor.data = [-1 if x < .9 and i >= 116 else 0 for j in range(160) for i in range(160)]
                elif partial:
                    # A single uncertain cell interrupts the straight path to
                    # the viewpoint at 1.475 m. Reveal the rest only once stopped.
                    if supervisor.survey and supervisor.survey.arrival and not supervisor.survey.leg:
                        assert not g.armed and not v and not w and .3 < x < .85, (x, v, w)
                        revealed = True
                        floor.data = [0]*160**2
                    else:
                        floor.data = [-1 if i >= 116 else 0 for j in range(160) for i in range(160)]
                        floor.data[80*160+102] = 50
                elif clearance:
                    # The goal is behind us. The forward arc is blocked,
                    # but a straight backup clears the rear-right corner.
                    if supervisor.survey and supervisor.survey.arrival and not supervisor.survey.leg:
                        revealed = True
                    floor.data = [-1 if not revealed and i < 44 else 0 for j in range(160) for i in range(160)]
                    floor.data[80*160+87] = floor.data[71*160+80] = 100
                elif reverse:
                    # Too little clear approach for a minimum-length goal.
                    if backup_end and not g.armed and not v and not w:
                        revealed = True
                    floor.data = [-1 if not revealed and i >= 116 else 0 for j in range(160) for i in range(160)]
                    if not revealed:
                        floor.data[80*160+93] = 50
                elif bend:
                    # A 90 cm corridor turns left at x = 0.70 m.
                    floor.data = [100 if not (71 <= j < 89 and i < 103 or 85 <= i < 103 and j >= 71)
                                  else -1 if y < .42 and j >= 103 else 0
                                  for j in range(160) for i in range(160)]
                elif corridor:
                    # A 90 cm wide diagonal passage with a frontier at 1.75 m.
                    scale = .05/math.sqrt(2.)
                    floor.data = [100 if abs(i-j)*scale >= .45 else
                                  -1 if x < .60 and (i+j-159)*scale > 1.75 else 0
                                  for j in range(160) for i in range(160)]
                else:
                    end = 116 if x < .8 else 144 if x < 2. else 160
                    floor.data = [100 if block_exit and x >= .65 and i == 80 else -1 if i >= end else 0
                                  for j in range(160) for i in range(160)]
                    if clipped:
                        # The start is 30.6 cm from the obstacle. A corner
                        # of its 5 cm cell is only 25.5 cm away.
                        floor.data[86*160+77] = 100
                    if snapped:
                        floor.data[84*160+73] = 100
                    if block_strip and recovery_stop:
                        # At rest the robot and the exit are clear, but a
                        # newly unknown cell is too close to the backup.
                        floor.data[80*160+int((x+4.-.40)/.05)] = -1
                grid.publish(floor)
            m = Odometry()
            m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, 'odom', 'base_link'
            m.pose.pose.position.x, m.pose.pose.position.y = x, y
            m.pose.pose.orientation = euler_to_quaternion(0., 0., yaw)
            m.twist.twist.linear.x, m.twist.twist.angular.z = v, w
            odom.publish(m)
            # The Jazzy controller reads /odom for velocity-scaled lookahead.
            wheel_odom.publish(m)
            scan.header.stamp = stamp
            if recovery:
                # Clear the temporary front obstacle when backup starts,
                # even when the only command from the behaviour server is zero.
                blocked = x >= (.76 if block_strip else .18) and 'drive/behavior' not in g.last_stamp
                # Keep the G test obstacle at x = .55 as the chassis
                # approaches. A constant range moves it away with the rover.
                # Leave the staged Explore recovery at its original range.
                obstacle = .32 if explore_recovery else max(.21, .55-x)
                for beam in range(170, 191):
                    scan.ranges[beam] = obstacle if blocked else 9.
            scans.publish(scan)
            a, b = TransformStamped(), TransformStamped()
            a.header.stamp = b.header.stamp = stamp
            a.header.frame_id, a.child_frame_id = 'map', 'odom'
            a.transform.translation.x = map_shift
            b.header.frame_id, b.child_frame_id = 'odom', 'base_link'
            b.transform.translation.x, b.transform.translation.y = x, y
            b.transform.rotation = m.pose.pose.orientation
            transform.sendTransform([a, b])
            for _ in range(16):
                executor.spin_once(timeout_sec=.0003)
            while paths:
                if shifted and supervisor.survey and supervisor.survey.started == shifted:
                    new_paths += 1
                for pose in paths.pop().poses:
                    path_offset = max(path_offset, abs(pose.pose.position.y))
            try:
                status = json.loads(peer.recv(65536))
            except BlockingIOError:
                continue
            assert not status['error'], status
            state = status['state']
            message = (state, status['step'], status['inhibit'], status['reason'])
            if previous != message or int(now-start) != int(now-start-.11):
                print(message, 'at', round(x, 2), round(y, 2), round(yaw,2), 'planned detour', round(path_offset, 2))
                previous = message
            request = dict(action='heartbeat', version=2, ticket=status['ticket'],
                           revision=status['revision'], epoch=status['epoch'])
            if status['switching']:
                assert not g.armed and not g.ramp_direction
            elif survey and status['mode'] == 'mission':
                if not (reverse or explore_recovery or clearance):
                    assert 'drive/behavior' not in seen
                    assert v >= 0
                if partial and supervisor.nav_sent:
                    leg, plan = supervisor.survey.leg, bridge.mission.planned
                    assert leg == plan[:len(leg)] and leg[-1][0] < .85 < plan[-1][0]
                if (clipped or snapped) and supervisor.nav_sent and not checked_start:
                    # The observer releases its grid when the survey ends.
                    view = bridge.mission.explorer.latest[1]
                    assert view.linked_cell((0., 0.)) and view.clear((0., 0.)) == snapped
                    if snapped:
                        plan = bridge.mission.planned
                        assert not view.clear(plan[0]) and view.clear(plan[1]), plan[:2]
                        assert supervisor.survey.leg[:2] == ((0., 0.), plan[1])
                    checked_start = True
                if (state == 'idle' and not requested_explore and not status['inhibit'] and now-start > 5
                        and bridge.mission.client.server_is_ready() and not bridge.mission.explore_inhibit()):
                    assert status['can_explore']
                    requested_explore = True
                    request.update(action='explore')
                if interrupt and state == 'running' and x > .20 and takeover_x is None:
                    takeover_x = x
                    request.update(action='manual')
                if interrupt and state == 'paused':
                    assert returned_x is not None and not g.armed and not bridge.mission.nav_busy, status
                    if not resumed and not status['inhibit']:
                        resumed = True
                        request.update(action='resume')
                elif state == 'paused':
                    assert not g.armed and not bridge.mission.nav_busy and not v and not w, status
                    if block_strip:
                        assert recovery_stop and 'No clear mapped space' in status['reason'], status
                        assert not backup_start and seen == {'drive/nav2'}, seen
                        print('PASS fresh map vetoed Nav2 recovery before any reverse motion.')
                        return
                    assert ((block_exit and 'route back' in status['reason']) or
                            (block_front and 'Front blocked' in status['reason']) or
                            (block_rear and 'Rear blocked' in status['reason']) or
                            (lose_link and 'Supervision lost' in status['reason'])), status
                    print('PASS supervised exploration stopped:', status['reason'])
                    return
                if state == 'completed':
                    if turnaround:
                        assert not g.armed and status['survey']['legs'] == 2 and x >= .9, status
                        first = supervisor.survey.visited[0]
                        assert first[0] > 0 and abs(first[1]) > .2 and peak_error > .2
                        print('PASS 177 degree turn via a checked offset waypoint and forward arrival.')
                        return
                    if drift:
                        assert shifted and new_paths and supervisor.survey.replans == 0
                        print('PASS Nav2 updated its plan after 25 cm of lateral slip.')
                    if bend:
                        assert not g.armed and y >= .42 and .50 < x < .90, (x, y, status)
                        assert status['survey']['legs'] == 2 and seen == {'drive/nav2'}, status
                        corner, goal = supervisor.survey.visited
                        assert abs(corner[0]-goal[0]) < .06 and abs(corner[1]) < .05
                        print('PASS Nav2 rounded the corner in a 90 cm corridor with two forward goals.')
                        return
                    if corridor:
                        assert not g.armed and x >= .60 and abs(x-y) < .12, status
                        assert status['survey']['legs'] == 1 and seen == {'drive/nav2'}, status
                        print('PASS Nav2 reached a frontier in a diagonal 90 cm corridor.')
                        return
                    if correction:
                        target = supervisor.survey.visited[-1]
                        error = math.dist((x+map_shift, y), target)
                        assert map_shift and error <= HARDWARE.xy_goal_tolerance + floor.info.resolution, error
                        print(f'PASS mid-leg SLAM correction, settled map error {error*100:.1f} cm.')
                    if partial:
                        assert revealed and not g.armed and not v and not w, status
                        assert status['survey']['legs'] == 1 and seen == {'drive/nav2'}, status
                        print('PASS shortened leg, standstill and fresh map before reassessment.')
                        return
                    if reverse or explore_recovery or clearance:
                        assert backup_start and backup_end and not g.armed and not v and not w, status
                        # The synthetic chassis stops instantly without rolling on.
                        moved = math.dist(backup_start, backup_end)
                        assert abs(moved-SETTINGS.backup_command_distance) < .04, moved
                        assert moved < SETTINGS.backup_distance, moved
                        if clearance:
                            assert recovery_stop and backup_stop and revealed
                            assert status['survey']['legs'] == 1 and seen == {'drive/nav2','drive/behavior'}, status
                            print('PASS two mapped stops, one checked backup past a cell corner and forward arrival.')
                            return
                        if reverse:
                            assert not block_rear and revealed and status['survey']['legs'] == 0
                            assert seen == {'drive/behavior'} and yaw == .25, seen
                            print('PASS straight backup, standstill and fresh map without a frontier arrival.')
                            return
                        assert directions[:6] == [0, 1, 0, -1, 0, 1], directions
                        assert status['survey']['legs'] == 2 and seen == {'drive/nav2','drive/behavior'}, status
                        print('PASS Nav2 recovery, checked straight backup, stop and new forward goal.')
                        return
                    assert not (lose_link or block_exit or block_front or block_rear or g.armed) and x >= 2.
                    assert not interrupt or resumed
                    assert status['survey']['legs'] == 2 and seen == {'drive/nav2'}, status
                    if turn:
                        assert peak_error > SETTINGS.path_deviation, peak_error
                        print(f'PASS 152 degree start, forward navigation with {peak_error*100:.1f} cm lateral excursion.')
                    if clipped or snapped:
                        assert checked_start
                        print('PASS checked departure and exit with a clipped start.')
                    print('PASS two checked exploration legs and standstill after the last frontier.')
                    return
                if lose_link and (backup_start if reverse else x > .15):
                    lost = lost or now
                    assert now-lost < 2., status
                    continue
                peer.send(json.dumps(request).encode())
                continue
            elif status['mode'] == 'manual':
                if state == 'idle':
                    assert not g.armed
                    if not requested_mission:
                        requested_mission = True
                        request.update(action='mission')
                elif interrupt:
                    assert state == 'paused' and not g.armed and not bridge.mission.nav_busy
                    if returned_x is None:
                        returned_x = x
                        request.update(action='mission')
                else:
                    assert state == 'paused' and not bridge.mission.nav_busy
                    if status['drive']['ready']:
                        if not g.armed:
                            request.update(action='drive', intent='ARM')
                        elif x > takeover_x - .08:
                            request.update(action='drive', intent='S')
                        else:
                            returned_x = x
                            request.update(action='mission')
            elif handover and state == 'running' and takeover_x is None and x >= .24:
                takeover_x = x
                request.update(action='manual')
            elif state == 'paused':
                assert returned_x is not None and not g.armed and status['step'] == 1 and not resumed, message
                if not status['inhibit']:
                    request.update(action='resume')
                    resumed = True
            elif state == 'idle' and not requested_stage:
                # Two idle reports can arrive before the new revision is visible.
                requested_stage = True
                request.update(action='stage', plan=dict(radio='supervised', failure='pause',
                                                       steps=[['G',goal,0.],['D',.25],['W',0.]]))
            if state == 'ready' and not status['inhibit'] and now-start > 5.:
                request.update(action='start')
            if state == 'waiting':
                request.update(action='continue')
            if state == 'completed':
                assert not g.armed and x > goal-.3
                if blocked_backup:
                    assert 'drive/behavior' in g.last_stamp and 'drive/behavior' not in seen, seen
                    assert -1 not in directions and directions[:4] == [0, 1, 0, 1], directions
                    print('PASS Nav2 declined blocked backup, stopped and replanned without reversing.')
                elif recovery:
                    assert seen == {'drive/nav2','drive/behavior','drive/mission'}, seen
                    assert directions[:6] == [0, 1, 0, -1, 0, 1], directions
                    print('PASS Nav2 stopped, backed up, stopped, resumed the path and finished.')
                elif handover:
                    assert resumed and returned_x <= takeover_x-.08
                    assert seen == {'drive/nav2','drive/mission','b'*32}, seen
                    print('PASS Nav2 cancelled, reversed manually, replanned to the original goal and finished.')
                else:
                    assert seen == {'drive/nav2','drive/mission'} and path_offset > .25, seen
                    print('PASS Nav2 planned around the obstacle, reached goal, ran D, waited and stopped.')
                return
            assert state != 'aborted', status
            peer.send(json.dumps(request).encode())
        raise AssertionError(('Timeout', seen, previous, x, y))
    finally:
        for process in processes:
            process.terminate()
        peer.close()
        executor.shutdown()
        bridge.shutdown()
        bridge.destroy_node()
        sim.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
