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


def post_range(dx, dy, angle):
    """Cast a ray at a 9 cm radius post from a sensor's own origin."""
    proj = dx*math.cos(angle) + dy*math.sin(angle)
    cross = dx*math.sin(angle) - dy*math.cos(angle)
    return proj-math.sqrt(.09**2-cross**2) if proj > 0 and abs(cross) < .09 else 9.


def obstacle_scan(x, y, yaw, obstacle):
    """Ray-cast a post absent from the static map, using the rear-facing laser."""
    if obstacle is None:
        return [9.]*361
    dx = obstacle[0] - x + .09*math.cos(yaw)
    dy = obstacle[1] - y + .09*math.sin(yaw)
    return [post_range(dx, dy, yaw + math.radians(degree)) for degree in range(361)]


def main():
    if (set(os.listdir('/sys/class/net')) != {'lo'} or Path('/dev/ttyAMA0').exists()
            or os.getenv('UGV_ISOLATED_TEST') != '1'):
        raise SystemExit('Use a disposable container with --network none and no rover devices')
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from geometry_msgs.msg import TransformStamped
    from std_srvs.srv import Trigger
    from nav_msgs.msg import Odometry, OccupancyGrid, Path as NavPath
    from sensor_msgs.msg import LaserScan
    from tf2_ros import TransformBroadcaster
    from ugv_bringup.mission_transport import SOCKET
    from ugv_bringup.utils.math_helpers import euler_to_quaternion

    frames = []
    uart = NS(in_waiting=0, write=frames.append, close=lambda: None)
    with patch.dict(sys.modules, serial=NS(Serial=lambda *a, **kw: uart, SerialException=OSError)):
        from ugv_bringup import serial_bridge
    handover = '--handover' in sys.argv
    rear_blocked = '--rear-blocked' in sys.argv
    sonar_only = '--sonar-only' in sys.argv
    sonar_stop = sonar_only or '--sonar-recovery' in sys.argv
    recovery = sonar_stop or rear_blocked or '--recovery' in sys.argv
    # Exercise the original detour independently of the return-to-goal
    # scenario. The latter uses a straight leg in open space.
    goal = .9 if handover else 1.8 if recovery else 3.3
    rclpy.init(args=['--ros-args','--params-file','config/rover_params.yaml','-p','drive_mode:=manual','-p','publish_tf:=false'])
    power = NS(sample=(0., None), stop=threading.Event())
    with patch.object(serial_bridge, 'PowerMonitor', return_value=power):
        bridge = serial_bridge.UGVSerialBridge()
    sim = Node('synthetic_floor')
    # An action endpoint can exist before activation. Wait for the manager
    # to finish bringing up the whole stack instead of guessing a startup time.
    lifecycle = sim.create_client(Trigger, 'lifecycle_manager_navigation/is_active')
    query = None
    query_deadline = 0.
    active = False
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
    floor.data = [100 if not recovery and 109 <= i <= 114 and 76 <= j <= 80 else 0
                  for j in range(160) for i in range(160)]
    grid.publish(floor)
    scan = LaserScan()
    scan.header.frame_id = 'laser' if recovery else 'base_link'
    scan.angle_min, scan.angle_max, scan.angle_increment = -math.pi, math.pi, math.pi/180
    scan.range_min, scan.range_max = .1, 10.
    scan.ranges = [9.]*361
    processes = []
    for package, name, topic in [
            ('controller','controller_server','nav2'), ('planner','planner_server',''),
            ('behaviors','behavior_server','behavior'), ('bt_navigator','bt_navigator',''),
            ('waypoint_follower','waypoint_follower',''), ('lifecycle_manager','lifecycle_manager','')]:
        args = [f'/opt/ros/jazzy/lib/nav2_{package}/{name}', '--ros-args',
                '--params-file', 'config/nav2_params.yaml', '--log-level','warn']
        if topic:
            args += ['-r', 'cmd_vel:=drive/'+topic]
        if name == 'lifecycle_manager':
            args += ['-r', '__node:=lifecycle_manager_navigation']
        processes.append(subprocess.Popen(args))
    peer = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    peer.connect(str(SOCKET))
    peer.send(json.dumps(dict(version=2, action='hello', owner='b'*32, resume=False)).encode())
    peer.setblocking(False)
    x = y = yaw = 0.
    last = start = time.monotonic()
    seen, previous, path_offset = set(), '', 0.
    takeover_x = returned_x = None
    resumed = False
    requested_epoch = None
    obstacle = reverse_x = None
    retreat = 0.
    replanned = False
    try:
        while time.monotonic()-start < 43.:
            now = time.monotonic()
            dt, last = now-last, now
            power.sample = (now, 0)
            cmd = json.loads(frames[-1]) if frames else dict(L=0., R=0.)
            # Decode the actual wheel commands using the odometry geometry.
            # Dividing the differential by two would hide a yaw-unit error.
            v, w = (cmd['R']+cmd['L'])/2, (cmd['R']-cmd['L'])/bridge.wheel_base
            x, y = x+v*math.cos(yaw)*dt, y+v*math.sin(yaw)*dt
            yaw += w*dt
            g = bridge.gate
            front = rear = right = 3.
            if recovery:
                if obstacle is None and x > .30:
                    obstacle = (x+.418, -.170) if sonar_stop else (x+.31, -.05)
                scan.ranges = obstacle_scan(x, y, yaw, None if sonar_only else obstacle)
                front = min(*scan.ranges[:31], *scan.ranges[-31:])
                if sonar_stop and obstacle:
                    # The sonar face is 15 cm ahead of the laser at x=-.09.
                    # It trips at ~28 cm. The laser sees the post at ~45 cm,
                    # or misses it entirely in the low-obstacle scenario.
                    dx = obstacle[0]-x-.06*math.cos(yaw)-.075*math.sin(yaw)
                    dy = obstacle[1]-y-.06*math.sin(yaw)+.075*math.cos(yaw)
                    right = min(3., post_range(dx, dy, yaw-.26))
                    if reverse_x is None:
                        assert front > .35 and .24 < right < .30, (front, right)
                if rear_blocked and retreat > .05:
                    # Above the normal 35 cm stop but too little remaining
                    # space to complete the retreat with its reserve.
                    rear = .46
                    scan.ranges[180] = rear
                if v < 0:
                    assert not sonar_only
                    assert g.owner == 'drive/mission' and not bridge.mission.nav_busy
                    assert v >= -.08 and abs(w) < .001 and obstacle
                    if reverse_x is None:
                        reverse_x = x
                    retreat = max(retreat, reverse_x-x)
                elif v > 0 and reverse_x is not None and g.owner == 'drive/nav2':
                    assert front >= .35 and .21 < retreat <= .25, (front, retreat)
                    replanned = True
            if g.key:
                seen.add(g.owner)
            for k, val in dict(chassis=12., moving=bool(v or w), laser_front=front >= .35, laser_rear=True,
                               sonar_front=right > .30, front=front, rear=rear, left_sonar=3., right_sonar=right).items():
                g.sample(k, val, now)
            stamp = sim.get_clock().now().to_msg()
            m = Odometry()
            m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, 'odom', 'base_link'
            m.pose.pose.position.x, m.pose.pose.position.y = x, y
            m.pose.pose.orientation = euler_to_quaternion(0., 0., yaw)
            m.twist.twist.linear.x, m.twist.twist.angular.z = v, w
            odom.publish(m)
            # The Jazzy controller reads /odom for velocity-scaled lookahead.
            wheel_odom.publish(m)
            scan.header.stamp = stamp
            scans.publish(scan)
            a, b = TransformStamped(), TransformStamped()
            a.header.stamp = b.header.stamp = stamp
            a.header.frame_id, a.child_frame_id = 'map', 'odom'
            b.header.frame_id, b.child_frame_id = 'odom', 'base_link'
            b.transform.translation.x, b.transform.translation.y = x, y
            b.transform.rotation = m.pose.pose.orientation
            transforms = [a, b]
            if recovery:
                laser = TransformStamped()
                laser.header.stamp = stamp
                laser.header.frame_id, laser.child_frame_id = 'base_link', 'laser'
                laser.transform.translation.x = -.09
                laser.transform.translation.z = .205
                laser.transform.rotation = euler_to_quaternion(0., 0., math.pi)
                transforms.append(laser)
            transform.sendTransform(transforms)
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
            if requested_epoch == status['epoch']:
                # The bridge may have queued another sample before processing
                # our request. Only echo it, never replay an operator action.
                peer.send(json.dumps(request).encode())
                continue
            if status['switching']:
                assert not g.armed and not g.ramp_direction
            elif status['mode'] == 'manual':
                if state == 'idle':
                    assert not g.armed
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
                if sonar_only:
                    assert status['reason'].startswith('No LiDAR match'), status
                    assert not (g.armed or v or w or bridge.mission.nav_busy or retreat)
                    print('PASS Sonar-only stop held without reversing.')
                    return
                if rear_blocked:
                    assert status['reason'] == 'Insufficient space behind rover', status
                    assert .05 < retreat < .08 and not replanned
                    assert not (g.armed or v or w or bridge.mission.nav_busy)
                    print('PASS Lost rear clearance stopped recovery after', round(retreat, 3), 'm.')
                    return
                assert returned_x is not None and not g.armed and status['step'] == 1 and not resumed
                if not status['inhibit']:
                    request.update(action='resume')
                    resumed = True
            elif state == 'idle':
                request.update(action='stage', plan=dict(radio='supervised', failure='pause',
                                                       steps=[['G',goal,0.],['D',.25],['W',0.]]))
                if recovery:
                    assert status['recovery_supported']
                    request['plan'].update(recovery='auto')
            if state == 'ready' and not status['inhibit']:
                if query and query.done():
                    active = query.result().success
                    query = None
                elif query and now >= query_deadline:
                    # Discovery can outlive a previous test. Retry only the
                    # read-only readiness check, never the mission request.
                    query.cancel()
                    query = None
                if active:
                    request.update(action='start')
                elif query is None and lifecycle.service_is_ready():
                    query = lifecycle.call_async(Trigger.Request())
                    query_deadline = now + 2.
            if state == 'waiting':
                request.update(action='continue')
            if state == 'completed':
                assert not (rear_blocked or sonar_only)
                assert not g.armed and x > goal-.3
                if recovery:
                    assert replanned and path_offset > .18, (replanned, path_offset)
                    print('PASS Front stop, supervised retreat', round(retreat, 3),
                          'm, live scan detour, original goal reached and mission finished.')
                elif handover:
                    assert resumed and returned_x <= takeover_x-.08
                    assert seen == {'drive/nav2','drive/mission','b'*32}, seen
                    print('PASS Nav2 cancelled, reversed manually, replanned to the original goal and finished.')
                else:
                    assert seen == {'drive/nav2','drive/mission'} and path_offset > .25, seen
                    print('PASS Nav2 planned around the obstacle, reached goal, ran D, waited and stopped.')
                return
            assert state != 'aborted', status
            if request['action'] not in ('heartbeat', 'drive'):
                requested_epoch = status['epoch']
            if recovery and request['action'] in ('start', 'continue'):
                request['recovery'] = 'auto'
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
        for process in processes:
            process.wait(timeout=5.)


if __name__ == '__main__':
    main()
