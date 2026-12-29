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
    import yaml
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from geometry_msgs.msg import TransformStamped
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import GetState
    from nav_msgs.msg import Odometry, OccupancyGrid, Path as NavPath
    from launch import LaunchContext
    from nav2_common.launch import RewrittenYaml
    from sensor_msgs.msg import LaserScan
    from tf2_ros import TransformBroadcaster
    from ugv_bringup.clearance_log import FOLDER
    from ugv_bringup.frontiers import SETTINGS
    from ugv_bringup.mission_transport import SOCKET, VERSION
    from ugv_bringup.profile_store import launch_settings
    from ugv_bringup.utils.constants import HARDWARE
    from ugv_bringup.utils.math_helpers import euler_to_quaternion

    frames = []
    uart = NS(in_waiting=0, write=frames.append, close=lambda: None)
    with patch.dict(sys.modules, serial=NS(Serial=lambda *a, **kw: uart, SerialException=OSError)):
        from ugv_bringup import serial_bridge
    handover = '--handover' in sys.argv
    lose_link = '--explore-link' in sys.argv
    radio = 'independent' if '--explore-independent' in sys.argv else 'supervised'
    block_front = '--explore-front' in sys.argv
    block_rear = '--explore-rear' in sys.argv
    frozen = ''
    if '--explore-stall-left' in sys.argv or '--explore-stall-both' in sys.argv:
        frozen += 'L'
    if '--explore-stall' in sys.argv or '--explore-stall-both' in sys.argv:
        frozen += 'R'
    exit_collision = '--explore-clear-alternate' in sys.argv
    inside_margin = '--inside-margin' in sys.argv
    shift = '--explore-shift' in sys.argv
    recheck = '--explore-recheck' in sys.argv
    no_exit = '--explore-no-exit' in sys.argv
    lost_exit = '--explore-lost-exit' in sys.argv
    stale_map = '--explore-stale-map' in sys.argv
    depart = '--explore-depart' in sys.argv
    below = '--explore-below-minimum' in sys.argv
    block_departure = '--explore-block-departure' in sys.argv
    trail = '--explore-trail' in sys.argv
    wall = '--explore-wall' in sys.argv
    blocked_trail = '--explore-block-trail' in sys.argv
    blocked_home = '--explore-block-home' in sys.argv
    map_drift = '--explore-map-drift' in sys.argv
    exit_sign = (1 if '--explore-clear-front' in sys.argv else
                 -1 if '--explore-clear-rear' in sys.argv or exit_collision else 0)
    interrupt = '--explore-takeover' in sys.argv
    incomplete = '--explore-incomplete' in sys.argv
    corridor = '--explore-corridor' in sys.argv
    drift = '--explore-replan' in sys.argv
    turn = '--explore-turn' in sys.argv
    return_turn = '--explore-return' in sys.argv
    explore_recovery = '--explore-recovery' in sys.argv or (block_rear and not trail)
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
    if frozen:
        # Keep sending valid type-1001 packets even if neither track moves.
        # Only the unfrozen encoders follow their commanded speeds.
        left = right = left_distance = right_distance = 0.
        uart.in_waiting = 1

        def feedback():
            return json.dumps(dict(T=1001, L=left, R=right, v=1200,
                                   odl=round(left_distance / bridge.dist_scale),
                                   odr=round(right_distance / bridge.dist_scale))).encode()

        uart.readline = feedback
    sim = Node('synthetic_floor')
    executor = SingleThreadedExecutor()
    executor.add_node(sim)
    executor.add_node(bridge)
    navigator = sim.create_client(GetState, '/bt_navigator/get_state')
    lifecycle = None
    active = False
    transform = TransformBroadcaster(sim)
    odom = sim.create_publisher(Odometry, '/odometry/filtered', 1)
    if not frozen:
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
            scan.ranges[i] = scan.ranges[360-i] = .23 if inside_margin else .34
    processes = []
    _, nav, _ = launch_settings(HARDWARE)
    params = RewrittenYaml(source_file='config/nav2_params.yaml', param_rewrites=nav,
                           convert_types=True).perform(LaunchContext())
    effective = yaml.safe_load(Path(params).read_bytes())
    assert HARDWARE.robot_radius == .18
    for key in ('global_costmap', 'local_costmap'):
        costmap = effective[key][key]['ros__parameters']
        assert costmap['robot_radius'] == bridge.mission.explorer.settings.minimum_clearance == .23
        assert costmap['inflation_layer']['inflation_radius'] == .50
        if key == 'local_costmap':
            assert not costmap['obstacle_layer']['footprint_clearing_enabled']
            assert costmap['obstacle_layer']['scan']['clearing']
    assert bridge.mission.explorer.settings.travel_clearance == .30
    controller = effective['controller_server']['ros__parameters']
    assert controller['Retrace.desired_linear_vel'] == bridge.mission.reverse_speed
    assert controller['Retrace.use_collision_detection'] and controller['Retrace.allow_reversing']
    assert controller['Checked.use_collision_detection'] and not controller['Checked.allow_reversing']
    assert controller['Checked.desired_linear_vel'] <= HARDWARE.desired_linear_vel
    assert controller['Checked.lookahead_dist'] == .22
    assert controller['trail_goal.xy_goal_tolerance'] == .03
    assert controller['FollowPath']['desired_linear_vel'] == HARDWARE.desired_linear_vel
    assert not controller['FollowPath']['allow_reversing']
    assert controller['goal_checker']['xy_goal_tolerance'] == HARDWARE.xy_goal_tolerance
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

    def attach():
        connection = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        connection.connect(str(SOCKET))
        connection.send(json.dumps(dict(version=VERSION, action='hello', owner='b'*32, resume=False)).encode())
        connection.setblocking(False)
        return connection

    peer = attach()
    # Start away from map origin so a return to the Explore start would fail.
    x, y, yaw = 0., 0., 0.
    if survey:
        floor.info.origin.position.x = -5.
        x = -3.9
        if depart:
            x = -3.8875  # 26.25 cm ahead of the mapped wall
        if below:
            x = -3.93  # 22 cm ahead of the mapped wall
        if trail:
            yaw = -.55
        if turn:
            yaw = math.radians(152)
        if return_turn:
            # The last viewpoint will be past and to one side of home.
            floor.info.origin.position.y = -5.5
            x, y = -1.75, -1.5
        if corridor:
            floor.info.origin.position.x = -4.
            x = y = -2.2
            yaw = math.pi/4
    start_x = x
    goals = []
    moves = []
    bend = None
    reverse_commands = []
    map_shift = 0.
    saw_wait = path_changed = False
    if shift:
        # The worker starts 2 cm ahead of the fresh TF used for dispatch.
        update = bridge.mission.explorer.update

        def shifted_update(mode, pose, now):
            if mode == 'survey' and pose and not moves and not goals:
                pose = (pose[0]+.02, *pose[1:])
            update(mode, pose, now)

        bridge.mission.explorer.update = shifted_update
    navigate = bridge.mission.navigate
    reposition = bridge.mission.reposition

    def record_move(distance):
        assert not goals
        assert not no_exit and (not recheck or saw_wait)
        if shift:
            assert math.isclose(distance, .15, abs_tol=.001)
        if exit_collision and not moves:
            assert distance > 0
        else:
            assert exit_sign*distance > 0 and len(moves) == int(exit_collision)
        assert not bridge.mission.nav_busy and not bridge.gate.armed
        moves.append(distance)
        return reposition(distance)

    def record_goal(gx, gy, bearing):
        if survey:
            assert bearing is None and not bridge.mission.nav_busy and not bridge.gate.armed
            if exit_sign and not goals:
                assert moves and (x-start_x)*exit_sign >= abs(moves[-1]), (x, moves)
                assert not bridge.mission.supervisor.survey.visited
            if depart and not goals:
                view = bridge.mission.explorer.latest[1]
                assert bridge.mission.supervisor.survey.tight and view.linked_cell((gx, gy))
                assert not view.linked_cell((x, y)) and view.minimum_clear((x, y), (x, y))
            goals.append((gx, gy))
        return navigate(gx, gy, bearing)

    def verify_clearance_log():
        events = [json.loads(line) for line in (FOLDER/'events.jsonl').read_text().splitlines()]
        first, second = events[:2]
        assert all(e['inputs']['front'] == 3. and not e['dropped'] for e in events)
        assert first['current'] and first['grid']['rows'] and first['checks']
        if stale_map:
            assert [e['event'] for e in events] == ['waiting', 'timeout', 'stop']
            assert second['previous_stamp_ns'] == first['grid_stamp_ns']
            assert second['time_ns'] - first['time_ns'] >= (SETTINGS.map_timeout_s-.1)*1e9
        elif recheck or no_exit:
            assert first['event'] == 'waiting' and second['reassessment']
            assert second['event'] == ('exhausted' if no_exit else 'selected')
            assert second['grid_stamp_ns'] > first['grid_stamp_ns']
        if shift:
            assert math.isclose(first['worker_moves'][0], .10, abs_tol=.001)
            assert first['checks'][2][1] == 'destination'
            assert first['event'] == 'selected' and first['move_m'] == moves[0]
        if lost_exit:
            assert first['event'] == 'selected' and second['event'] == 'cancel'
            assert second['result'] == 'destination' and second['remaining_m'] > 0.
        assert events[-1]['event'] == 'stop'
        assert events[-1]['after'] == ('paused' if no_exit or lost_exit else 'next')
        print('PASS clearance diagnostics', [e['event'] for e in events])

    bridge.mission.navigate = record_goal
    bridge.mission.reposition = record_move
    last = start = time.monotonic()
    seen, previous, path_offset = set(), '', 0.
    directions = []
    takeover_x = returned_x = None
    last_grid = lost = 0.
    resumed = False
    shifted = None
    backup_start = None
    backup_end = None
    new_paths = 0
    try:
        # The checked legs after a retrace have a 0.20 m/s cruise ceiling.
        while time.monotonic()-start < (85. if trail else 60.):
            now = time.monotonic()
            dt, last = now-last, now
            power.sample = (now, 0)
            cmd = json.loads(frames[-1]) if frames else dict(L=0., R=0.)
            # Decode the actual wheel commands using the odometry geometry.
            # Dividing the differential by two would hide a yaw-unit error.
            left, right = cmd['L'], cmd['R']
            if frozen:
                if 'L' in frozen:
                    left = 0.
                if 'R' in frozen:
                    right = 0.
                left_distance += left * dt
                right_distance += right * dt
            v, w = (right+left)/2, (right-left)/bridge.wheel_base
            if trail and len(goals) == 1 and not bend:
                # A gently curving approach from unequal grip. The bridge
                # sees only measured odometry and TF, never this turn model.
                w = 1.65*v
            if trail and bend and (len(goals) == 1 or blocked_home) and (v or w):
                assert left < 0 and right < 0 and bridge.gate.owner == 'drive/nav2', cmd
                assert abs(v) <= bridge.mission.reverse_speed+1e-5 and not wall, cmd
                assert len(goals) == 1
                reverse_commands.append((left, right, yaw))
            if survey and v < 0:
                if backup_start is None:
                    backup_start = (x, y)
                backup_end = (x, y)
            if survey:
                assert cmd['L'] * cmd['R'] >= 0., cmd
                if exit_sign and not goals and (v or w):
                    assert not w and v*exit_sign > 0 and bridge.gate.owner == 'drive/behavior', cmd
            if recovery:
                assert v or not w, 'Expected both tracks stopped between changes of direction'
                direction = 1 if v > 0 else -1 if v < 0 else 0
                if not directions or directions[-1] != direction:
                    directions.append(direction)
            # Simulate tracks slipping until Nav2's progress checker triggers
            # recovery. The rear is clear, so a local costmap collision cannot
            # turn this into a test of a correctly declined backup instead.
            if not (explore_recovery and v > 0 and backup_start is None):
                x, y = x+v*math.cos(yaw)*dt, y+v*math.sin(yaw)*dt
                yaw += w*dt
            supervisor = bridge.mission.supervisor
            g = bridge.gate
            if drift and supervisor.nav_sent and v > .08 and not shifted:
                shifted = supervisor.started
                y += .25  # Nav2 should replan without replacing the G.
            if g.key:
                seen.add(g.owner)
            # For an independent clearance move, disconnect while reversing
            # before injecting the obstacle, even if the first status lags.
            obstruct_rear = (block_rear and backup_start is not None
                             and (not exit_sign or radio != 'independent' or bool(lost)))
            if not frozen:
                g.sample('chassis', 12., now)
                g.sample('moving', bool(v or w), now)
            for k, val in dict(laser_front=True,
                               laser_rear=not obstruct_rear,
                               sonar_front=not (block_front and x-start_x >= .25), front=3., rear=3.,
                               left_sonar=3., right_sonar=3.).items():
                g.sample(k, val, now)
            stamp = sim.get_clock().now().to_msg()
            if survey and (now-last_grid > 1. or (lost_exit and v and not path_changed)
                           or (block_departure and v and not path_changed)
                           or (blocked_trail and reverse_commands and not path_changed)):
                last_grid = now
                # Send a clear map with the same source time during the wait.
                if not (stale_map and saw_wait):
                    floor.header.stamp = stamp
                if trail:
                    s = supervisor.survey
                    if s and s.visited and not bend:
                        bend = x, y, yaw
                    if not bend:
                        floor.data = [-1 if i >= 46 else 0 for j in range(160) for i in range(160)]
                    elif not s.avoid:
                        # Two corners on the right block both straight moves.
                        # The reverse curve bends away from the second corner.
                        bx, by, angle = bend
                        floor.info.origin.position.x = bx-3.98*math.cos(angle)+4.27*math.sin(angle)
                        floor.info.origin.position.y = by-3.98*math.sin(angle)-4.27*math.cos(angle)
                        floor.info.origin.orientation = euler_to_quaternion(0., 0., angle)
                        floor.data = [0]*25600
                        floor.data[79*160+73] = floor.data[79*160+80] = 100
                        if wall:
                            for i in range(160):
                                floor.data[79*160+i] = 100
                        if blocked_trail and reverse_commands:
                            path_changed = True
                            floor.data[88*160+72] = 100
                    else:
                        floor.info.origin.position.x, floor.info.origin.position.y = -5., -4.
                        floor.info.origin.orientation = euler_to_quaternion(0., 0., 0.)
                        # The best-ranked goal has a new endpoint but crosses
                        # the same approach. A second frontier is off to the side.
                        floor.data = [-1 if not blocked_home and len(s.visited) < 2
                                      and (i >= 64 or (j >= 111 and 18 <= i <= 39))
                                      else 0 for j in range(160) for i in range(160)]
                elif incomplete:
                    # A frontier beyond a gap narrower than the rover.
                    floor.data = [100 if i == 126 and j != 80 else -1 if i >= 145 else 0
                                  for j in range(160) for i in range(160)]
                elif return_turn:
                    floor.data = [-1 if x < 0. and i >= 126 else 0 for j in range(160) for i in range(160)]
                elif corridor:
                    scale = .05/math.sqrt(2.)
                    floor.data = [100 if abs(i-j)*scale >= .45 else
                                  -1 if x < -1.6 and (i+j-159)*scale > -1. else 0
                                  for j in range(160) for i in range(160)]
                else:
                    # Reveal the next frontier en route. The active goal
                    # must not be shortened, cancelled or replaced.
                    end = 64 if x < -2.9 else 88 if x < -1.7 else 160
                    # Keep the original straight/recheck scenarios in a
                    # pocket with no frontier to leave for until recovery.
                    if (exit_sign or no_exit) and not goals and not (moves and abs(x-start_x) > .04):
                        end = 160
                    floor.data = [-1 if i >= end else 0 for j in range(160) for i in range(160)]
                    if depart or below:
                        if block_departure and v:
                            path_changed = True
                        for j in range(160):
                            floor.data[j*160+16] = 100
                            if path_changed:
                                floor.data[j*160+26] = 100
                    if exit_sign:
                        # A side obstacle inside the selection margin. Only
                        # one straight direction increases the separation.
                        column = 21 if exit_collision else 20 if exit_sign > 0 else 23
                        floor.data[85*160+column] = 100
                    if lost_exit and v:
                        path_changed = True
                    wall = (no_exit or recheck) and not saw_wait
                    if wall or (no_exit and not stale_map) or path_changed:
                        # Alongside a continuous wall neither endpoint clears it.
                        for i in range(end):
                            floor.data[85*160+i] = 100
                grid.publish(floor)
            m = Odometry()
            m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, 'odom', 'base_link'
            m.pose.pose.position.x, m.pose.pose.position.y = x, y
            m.pose.pose.orientation = euler_to_quaternion(0., 0., yaw)
            m.twist.twist.linear.x, m.twist.twist.angular.z = v, w
            odom.publish(m)
            # The Jazzy controller reads /odom for velocity-scaled lookahead.
            if not frozen:
                wheel_odom.publish(m)
            scan.header.stamp = stamp
            if exit_collision:
                # The live costmap alone sees an obstacle in the first exit.
                for beam in range(170, 191):
                    scan.ranges[beam] = .23 if inside_margin else .32 if len(moves) < 2 else 9.
            if recovery and not explore_recovery:
                # Clear the temporary front obstacle when backup starts,
                # even when the only command from the behaviour server is zero.
                blocked = x-start_x >= .18 and 'drive/behavior' not in g.last_stamp
                # Keep the recovery test obstacle outside the padded body
                # when the rover stops, so reversing is still possible.
                obstacle = max(.32, .55-x)
                for beam in range(170, 191):
                    scan.ranges[beam] = obstacle if blocked else 9.
            scans.publish(scan)
            a, b = TransformStamped(), TransformStamped()
            a.header.stamp = b.header.stamp = stamp
            a.header.frame_id, a.child_frame_id = 'map', 'odom'
            a.transform.translation.x = 0.
            if map_drift and reverse_commands:
                # Small TF corrections in the direction of travel individually
                # pass the jump check but disagree with cumulative odometry.
                map_shift = min(.10, map_shift+.055*dt)
                a.transform.translation.x = -map_shift*math.cos(bend[2])
                a.transform.translation.y = -map_shift*math.sin(bend[2])
            b.header.frame_id, b.child_frame_id = 'odom', 'base_link'
            b.transform.translation.x, b.transform.translation.y = x, y
            b.transform.rotation = m.pose.pose.orientation
            transform.sendTransform([a, b])
            for _ in range(16):
                executor.spin_once(timeout_sec=.0003)
            waiting = supervisor.survey and supervisor.survey.recheck_stamp is not None
            if waiting:
                assert (recheck or no_exit or trail or below) and not moves and len(goals) == int(trail)
                assert not (g.armed or v or w or bridge.mission.nav_busy)
                saw_wait = True
            while paths:
                if shifted and supervisor.survey and supervisor.started == shifted:
                    new_paths += 1
                for pose in paths.pop().poses:
                    path_offset = max(path_offset, abs(pose.pose.position.y))
            if peer is None:
                # No relay, status reads or heartbeats until the Pi stops.
                if supervisor.state not in ('paused', 'aborted', 'completed'):
                    continue
                peer = attach()
            try:
                status = json.loads(peer.recv(65536))
            except BlockingIOError:
                continue
            assert not status['error'], status
            # Discovery can precede activation by several seconds. Keep
            # publishing TF, scans and operator heartbeats while waiting.
            if not active and navigator.service_is_ready():
                if lifecycle is None:
                    lifecycle = navigator.call_async(GetState.Request())
                elif lifecycle.done():
                    active = lifecycle.result().current_state.id == State.PRIMARY_STATE_ACTIVE
                    lifecycle = None
            state = status['state']
            message = (state, status['step'], status['inhibit'], status['reason'])
            if previous != message or int(now-start) != int(now-start-.11):
                print(message, 'at', round(x, 2), round(y, 2), round(yaw,2), 'planned detour', round(path_offset, 2))
                previous = message
            request = dict(action='heartbeat', version=VERSION, ticket=status['ticket'],
                           revision=status['revision'], epoch=status['epoch'])
            if status['switching']:
                assert not g.armed and not g.ramp_direction
            elif survey and status['mode'] == 'mission':
                if (state == 'idle' and not requested_explore and not status['inhibit'] and active
                        and bridge.mission.client.server_is_ready()):
                    assert status['can_explore']
                    requested_explore = True
                    request.update(action='explore', radio=radio)
                if status['survey']:
                    assert status['survey']['radio'] == radio
                    # In the recovery case the tracks slip before any travel.
                    # Disconnect before the first backup, while driving forward.
                    # With both tracks stuck, only the motor commands reveal
                    # the start of the attempt. Disconnect before detection.
                    driving = (cmd['L'] or cmd['R']) if frozen else v
                    if radio == 'independent' and not lost and (waiting if recheck or trail else driving):
                        assert state == 'running'
                        if frozen:
                            assert supervisor.state == 'running'
                            print('Disconnecting operator before stall detection', cmd)
                        if trail:
                            assert saw_wait and len(goals) == 1 and not g.armed
                        elif recheck:
                            assert not moves and not goals and not g.armed
                        elif exit_sign:
                            assert moves and not goals
                        else:
                            assert len(goals) == 1 and backup_start is None
                        lost = now
                        peer.close()
                        peer = None
                        continue
                    if radio == 'independent' and state in ('completed', 'paused'):
                        assert lost, 'Test must disconnect during Explore'
                if interrupt and state == 'running' and x-start_x > .20 and takeover_x is None:
                    takeover_x = x
                    request.update(action='manual')
                if interrupt and state == 'paused':
                    assert returned_x is not None and not g.armed and not bridge.mission.nav_busy, status
                    if not resumed and not status['inhibit']:
                        resumed = True
                        request.update(action='resume')
                elif state == 'paused':
                    assert not g.armed and not bridge.mission.nav_busy and not v and not w, status
                    if below:
                        assert 'Low clearance' in status['reason'] and saw_wait and not goals and not moves
                        assert all(not (json.loads(f)['L'] or json.loads(f)['R']) for f in frames)
                        print('PASS 22 cm start rejected with a frontier in view')
                        return
                    if inside_margin and exit_collision:
                        assert 'Low clearance' in status['reason'] and not goals and len(moves) == 2
                        assert all(not (json.loads(f)['L'] or json.loads(f)['R']) for f in frames)
                        print('PASS scan inside the enlarged footprint blocked both actions')
                        return
                    if block_departure:
                        assert path_changed and len(goals) == 1 and not moves
                        assert 'Low clearance' in status['reason'], status
                        assert x-start_x < .20 and 'drive/behavior' not in seen
                        print('PASS new map blocked the checked departure')
                        return
                    if blocked_home:
                        assert 'Return to origin failed · Excluded approach' in status['reason'], status
                        assert reverse_commands and len(goals) in (2, 3) and goals[-1] == (0., 0.)
                        assert not moves and len(supervisor.survey.visited) == 1
                        print('PASS return to origin cannot reuse a failed approach')
                        return
                    if trail:
                        assert saw_wait and len(goals) == 1 and not moves and bool(reverse_commands) != wall
                        if wall:
                            assert 'Low clearance' in status['reason'], status
                        elif map_drift:
                            assert 'odometry disagreement' in status['reason'], status
                        elif blocked_trail:
                            assert path_changed and 'Backtrack · lost' in status['reason'], status
                        elif lose_link:
                            assert lost and 'Supervision lost' in status['reason'], status
                        else:
                            assert block_rear and 'Rear blocked' in status['reason'], status
                        print('PASS reverse path safety stop', status['reason'])
                        return
                    if no_exit or lost_exit:
                        assert not goals
                        writes = [json.loads(f) for f in frames]
                        moving = [bool(f['L'] or f['R']) for f in writes]
                        if no_exit:
                            assert saw_wait and not moves and not any(moving)
                            expected = 'Timed out waiting' if stale_map else 'No safe straight move'
                            assert expected in status['reason'], status
                        else:
                            assert path_changed and not saw_wait and len(moves) == 1
                            assert 'lost its clear path' in status['reason'], status
                            stop = moving.index(False, moving.index(True))
                            assert not any(moving[stop:])
                        print('PASS', status['reason'])
                        return
                    if frozen:
                        assert radio != 'independent' or lost
                        assert len(goals) == 1 and not moves and backup_start is None
                        for side, distance in [('L', left_distance), ('R', right_distance)]:
                            if side in frozen:
                                assert distance == 0., (side, distance)
                            else:
                                assert distance > bridge.dist_scale, (side, distance)
                        writes = [json.loads(f) for f in frames]
                        limit = serial_bridge.PROTECTION.stall_min_speed
                        assert any(all(f[s] >= limit for s in frozen) for f in writes)
                        # The bridge reports the first qualifying track. Both
                        # tracks must stay at zero from the first stop onward.
                        names = {'L': 'left', 'R': 'right'}
                        reasons = {f'Suspected {names[s]} track stall' for s in frozen}
                        assert status['reason'] in reasons, status
                        zero = dict(T=1, L=0., R=0.)
                        first_drive = next(i for i, f in enumerate(writes) if f != zero)
                        stop = writes.index(zero, first_drive)
                        assert all(f == zero for f in writes[stop:])
                        print('PASS', radio, 'frozen', frozen, status['reason'],
                              'both tracks stopped and Nav2 cancelled.')
                        return
                    assert ((block_front and 'Front blocked' in status['reason']) or
                            (block_rear and backup_start and 'Rear blocked' in status['reason']) or
                            (lose_link and 'Supervision lost' in status['reason'])), status
                    assert len(goals) == (0 if exit_sign else 1), goals
                    print('PASS', radio, 'exploration stopped:', status['reason'])
                    return
                if state == 'completed':
                    if trail:
                        assert not (wall or block_rear or blocked_trail or blocked_home or lose_link or map_drift)
                        assert saw_wait and not moves
                        assert len(reverse_commands) > 5
                        assert abs(reverse_commands[-1][2]-bend[2]) > .20
                        assert goals[1][0] > goals[0][0]+.6 and goals[2][1] > .8, goals
                        assert goals[3:] in ([(0.,0.)], [(0.,0.)]*2), goals
                        assert len(supervisor.survey.visited) == 2 and not g.armed
                        assert math.hypot(x,y) < .3 and not (v or w)
                        print('PASS curved reverse, excluded route, side frontier and return')
                        return
                    assert not (below or no_exit or lost_exit or inside_margin or block_departure)
                    assert not recheck or saw_wait
                    assert not (lose_link or block_front or block_rear or frozen or g.armed or v or w)
                    assert not interrupt or resumed
                    assert not drift or (shifted and new_paths)
                    assert goals[-1] == (0., 0.) and math.hypot(x, y) < .3, (goals, x, y)
                    expected = 'incomplete' if incomplete else 'complete'
                    assert status['survey']['coverage'] == expected and 'Returned to origin' in status['reason']
                    count = 0 if incomplete else 1 if corridor or return_turn else 2
                    assert status['survey']['legs'] == count, status
                    assert len(goals) == count + 1 + int(interrupt), goals
                    if return_turn:
                        assert goals[0][0] > 0. and goals[0][1] < -1., goals
                    if count == 2:
                        assert math.isclose(goals[0][0], -2.125, abs_tol=.001), goals
                        assert math.isclose(goals[-2][0], -.925, abs_tol=.001), goals
                    if explore_recovery:
                        assert directions[:6] == [0, 1, 0, -1, 0, 1], directions
                        assert backup_start and math.dist(backup_start, backup_end) > .4
                        assert seen == {'drive/nav2','drive/behavior'}, seen
                    if exit_sign:
                        assert len(moves) == 1+int(exit_collision)
                        assert seen == {'drive/nav2','drive/behavior'}, seen
                        print('PASS straight clearance move:', moves)
                    print('PASS', radio, 'G goals and return to origin:', goals, expected)
                    return
                if lose_link and (reverse_commands if trail else x-start_x > .15):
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
                if inside_margin and blocked_backup:
                    assert not g.armed and not bridge.mission.nav_busy and 'Nav2 aborted' in status['reason']
                    assert all(not (json.loads(f)['L'] or json.loads(f)['R']) for f in frames)
                    print('PASS rear scan inside the enlarged footprint prevented movement')
                    return
                assert returned_x is not None and not g.armed and status['step'] == 1 and not resumed, message
                if not status['inhibit']:
                    request.update(action='resume')
                    resumed = True
            elif state == 'idle' and not requested_stage:
                # Two idle reports can arrive before the new revision is visible.
                requested_stage = True
                request.update(action='stage', plan=dict(radio='supervised', failure='pause',
                                                       steps=[['G',goal,0.],['D',.25],['W',0.]]))
            if state == 'ready' and not status['inhibit'] and active:
                request.update(action='start')
            if state == 'waiting':
                request.update(action='continue')
            if state == 'completed':
                assert not inside_margin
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
        if peer is not None:
            peer.close()
        executor.shutdown()
        bridge.shutdown()
        bridge.destroy_node()
        sim.destroy_node()
        rclpy.try_shutdown()
        if trail and sys.exc_info()[0] is None:
            events = [json.loads(line) for line in (FOLDER/'events.jsonl').read_text().splitlines()]
            names = [e['event'] for e in events]
            print('Trail diagnostics', names)
            assert not any(e['dropped'] for e in events)
            assert names[:2] == ['waiting', 'exhausted']
            assert names.count('backtrack') == int(not wall)
            if wall:
                assert 'backtrack_declined' in names
            elif blocked_trail or block_rear or lose_link or map_drift:
                assert names[-1] == 'stop' and 'backtrack_verified' not in names
            else:
                assert 'backtrack_verified' in names and 'route_excluded' in names
                assert names.count('route_checked') == (0 if blocked_home else 2)
        if (recheck or no_exit or shift or lost_exit) and sys.exc_info()[0] is None:
            verify_clearance_log()
        if depart and sys.exc_info()[0] is None:
            events = [json.loads(line) for line in (FOLDER/'events.jsonl').read_text().splitlines()]
            assert events[0]['event'] == 'route_checked' and events[0]['tight_start']
            assert events[0]['minimum_clearance_m'] == .23 and events[0]['clearance_m'] == .30
            assert not moves and all(not e['dropped'] for e in events)
            assert 'drive/nav2' in seen and 'drive/behavior' not in seen


if __name__ == '__main__':
    main()
