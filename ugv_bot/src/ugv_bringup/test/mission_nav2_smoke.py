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
    from ugv_bringup.exploration import closest_point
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
    reverse = '--explore-reverse' in sys.argv or correction
    turn = '--explore-turn' in sys.argv
    partial = '--explore-partial' in sys.argv
    repeat_drift = '--explore-replan-limit' in sys.argv
    drift = '--explore-replan' in sys.argv or repeat_drift
    survey = ('--explore' in sys.argv or reverse or turn or partial or drift or lose_link or block_exit
              or block_front or block_rear or interrupt)
    requested_mission = requested_explore = requested_stage = False
    blocked_backup = '--blocked-backup' in sys.argv
    recovery = '--recovery' in sys.argv or blocked_backup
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
    yaw = .25 if reverse else 0.  # Exercise steering during the initial reverse ramp.
    if turn:
        yaw = 1.25  # Open floor with a steep approach to the first path.
    peak_error = 0.
    last = start = time.monotonic()
    seen, previous, path_offset = set(), '', 0.
    directions = []
    takeover_x = returned_x = None
    last_grid = lost = 0.
    resumed = False
    revealed = False
    shifted = set()
    replanned = 0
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
            if recovery:
                assert v or not w, 'Expected both tracks stopped between changes of direction'
                direction = 1 if v > 0 else -1 if v < 0 else 0
                if not directions or directions[-1] != direction:
                    directions.append(direction)
            x, y = x+v*math.cos(yaw)*dt, y+v*math.sin(yaw)*dt
            yaw += w*dt
            supervisor = bridge.mission.supervisor
            g = bridge.gate
            if correction and x < -.30:
                # Keep wheel odometry continuous as SLAM moves the robot
                # 12 cm farther from its original map target.
                map_shift = .12
            if drift and supervisor.survey and supervisor.nav_sent:
                run = supervisor.survey
                if run.replans > replanned:
                    assert run.legs == 0 and not g.armed and not v and not w
                    assert bridge.mission.explorer.latest[0] >= run.since > max(shifted)
                    replanned = run.replans
                # Synthetic lateral slip on open floor. Exercise real cancellation
                # and planning without sending a Resume request.
                if abs(v) > .08 and run.started not in shifted and (repeat_drift or not shifted):
                    y += .25 if y < .12 else -.25
                    assert closest_point((x, y), run.leg)[1] > SETTINGS.max_path_deviation
                    shifted.add(run.started)
            if turn and supervisor.nav_sent and supervisor.survey:
                _, error = closest_point((x, y), supervisor.survey.leg)
                peak_error = max(peak_error, error)
            if g.key:
                seen.add(g.owner)
            for k, val in dict(chassis=12., moving=bool(v or w), laser_front=True,
                               laser_rear=not (block_rear and abs(x) >= .25),
                               sonar_front=not (block_front and x >= .25), front=3., rear=3.,
                               left_sonar=3., right_sonar=3.).items():
                g.sample(k, val, now)
            stamp = sim.get_clock().now().to_msg()
            if survey and now-last_grid > 1.:
                last_grid = now
                floor.header.stamp = stamp
                # Reveal a second opening, then finish the map. For the exit
                # test, close a door behind the rover while following the path.
                if partial:
                    # A single uncertain cell interrupts the straight path to
                    # the viewpoint at 1.475 m. Reveal the rest only once stopped.
                    if supervisor.survey and supervisor.survey.arrival and not supervisor.survey.leg:
                        assert not g.armed and not v and not w and .3 < x < .85, (x, v, w)
                        revealed = True
                        floor.data = [0]*160**2
                    else:
                        floor.data = [-1 if i >= 116 else 0 for j in range(160) for i in range(160)]
                        floor.data[80*160+102] = 50
                elif reverse:
                    # A single rear frontier disappears as the rover backs towards it.
                    floor.data = [-1 if x > -.6 and i < 50 else 0 for j in range(160) for i in range(160)]
                else:
                    end = 116 if x < .8 else 144 if x < 2. else 160
                    floor.data = [100 if block_exit and x >= .65 and i == 80 else -1 if i >= end else 0
                                  for j in range(160) for i in range(160)]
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
                blocked = x >= .18 and 'drive/behavior' not in g.last_stamp
                scan.ranges[180] = .32 if blocked else 9.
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
                assert 'drive/behavior' not in seen
                if not reverse:
                    assert v >= 0
                if partial and supervisor.nav_sent:
                    leg, plan = supervisor.survey.leg, bridge.mission.planned
                    assert leg == plan[:len(leg)] and leg[-1][0] < .85 < plan[-1][0]
                if state == 'idle' and not requested_explore and not status['inhibit'] and now-start > 5:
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
                    if repeat_drift:
                        assert 'Replan limit' in status['reason'] and status['survey']['legs'] == 0, status
                        assert replanned == SETTINGS.max_replans == len(shifted)-1
                        print('PASS repeated drift stopped after', replanned, 'automatic replans.')
                        return
                    assert ((block_exit and 'route back' in status['reason']) or
                            (block_front and 'Front blocked' in status['reason']) or
                            (block_rear and 'Rear blocked' in status['reason']) or
                            (lose_link and 'Supervision lost' in status['reason'])), status
                    print('PASS supervised exploration stopped:', status['reason'])
                    return
                if state == 'completed':
                    if drift:
                        assert not repeat_drift and len(shifted) == replanned == 1
                        assert supervisor.survey.replans == 0
                        print('PASS off-course brake, fresh map, new plan and automatic continuation.')
                    if partial:
                        assert revealed and not g.armed and not v and not w, status
                        assert status['survey']['legs'] == 1 and seen == {'drive/nav2'}, status
                        print('PASS shortened leg, standstill and fresh map before reassessment.')
                        return
                    if reverse:
                        assert not block_rear and not g.armed and not v and not w and x < -.6, status
                        assert status['survey']['legs'] == 1 and seen == {'drive/nav2'}, status
                        if correction:
                            target, = supervisor.survey.visited
                            error = math.dist((x+map_shift, y), target)
                            assert map_shift and error <= HARDWARE.xy_goal_tolerance + floor.info.resolution, error
                            print(f'PASS mid-leg SLAM correction, settled map error {error*100:.1f} cm.')
                        print('PASS checked reverse path, standstill and fresh map after the last frontier.')
                        return
                    assert not (lose_link or block_exit or block_front or block_rear or g.armed) and x >= 2.
                    assert not interrupt or resumed
                    assert status['survey']['legs'] == 2 and seen == {'drive/nav2'}, status
                    if turn:
                        assert SETTINGS.path_deviation < peak_error <= SETTINGS.max_path_deviation, peak_error
                        print(f'PASS open turn with {peak_error*100:.1f} cm peak tracking error.')
                    print('PASS two checked exploration legs and standstill after the last frontier.')
                    return
                if lose_link and abs(x) > .15:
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
