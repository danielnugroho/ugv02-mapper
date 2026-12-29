"""Jazzy integration check. Run only inside a network-isolated test container.

Use a fake UART, Pi health, EKF and NavigateToPose server. Keep the real
bridge timer, ROS messages, action client, drive checks and operator socket.
"""
import json
import math
import os
from copy import copy
from pathlib import Path
import subprocess
import sys
import threading
import time
from types import SimpleNamespace as NS
from unittest.mock import patch


def check_command_ownership(runtime):
    """Explore must admit and revoke Nav2 motion exactly like an uploaded G."""
    from geometry_msgs.msg import Twist
    from ugv_bringup.drive_policy import Gate
    from ugv_bringup.exploration import Survey
    from ugv_bringup.mission_supervisor import Supervisor
    from ugv_bringup.utils import constants as c

    for survey in (None, Survey()):
        for source, node, speed in [('drive/nav2', 'controller_server', .2),
                                    ('drive/behavior', 'behavior_server', -.15)]:
            io = copy(runtime)
            io.gate = gate = Gate(c, 'ros')
            io.supervisor = s = Supervisor(io)
            s.survey, s.state, s.nav_sent = survey, 'running', True
            io.handle = NS(cancel_goal_async=lambda: None)
            io.cancelling = io.cancel_sent = False
            now = time.monotonic()
            io.accepted_at = now-.1
            for k, v in dict(chassis=12., power=0, moving=False, laser_front=True, laser_rear=True,
                             sonar_front=True, front=2., rear=2., left_sonar=2., right_sonar=2.).items():
                gate.sample(k, v, now)
            msg = Twist()
            msg.linear.x = speed
            server = NS(node_name=node, node_namespace=io.node.get_namespace())
            with patch.object(io.node, 'get_publishers_info_by_topic', return_value=[server]):
                io.velocity(source, msg, time.time_ns(), now, .2, 1)
                assert not gate.armed  # Published before acceptance.
                io.velocity(source, msg, time.time_ns(), now, .01, 1)
                assert gate.armed and gate.velocity == (speed, 0.) and gate.owner == source
                s.stop('paused', 'Operator pause', now)
                assert io.cancel_sent and not gate.armed
                for stamp in (gate.reset_stamp-1, gate.reset_stamp+1):
                    io.velocity(source, msg, stamp, now+.03, .02, 1)
                    assert not gate.armed and gate.velocity == (0., 0.) and not gate.motion_until
                    assert gate.conflict_until > now
    print('PASS G and Explore share controller, recovery and cancellation checks.')

    for action, speed in [('drive_on_heading', .1), ('backup', -.1), ('follow_path', -.1),
                          ('follow_path', .2)]:
        io = copy(runtime)
        io.gate = gate = Gate(c, 'ros')
        io.supervisor = s = Supervisor(io)
        s.survey, s.state, s.nav_sent = Survey(), 'running', True
        path = action == 'follow_path'
        if path and speed < 0:
            s.survey.backtrack = object()
        source, other = ('drive/nav2', 'drive/behavior') if path else ('drive/behavior', 'drive/nav2')
        io.action, io.sending, io.handle = action, True, None
        io.cancelling = io.cancel_sent = False
        now = time.monotonic()
        for k, v in dict(chassis=12., power=0, moving=False, laser_front=True, laser_rear=True,
                         sonar_front=True, front=2., rear=2., left_sonar=2., right_sonar=2.).items():
            gate.sample(k, v, now)
        msg = Twist()
        msg.linear.x = speed
        server = NS(node_name='controller_server' if path else 'behavior_server',
                    node_namespace=io.node.get_namespace())
        with patch.object(io.node, 'get_publishers_info_by_topic', return_value=[server]):
            # A direct action can publish before its acceptance callback.
            io.velocity(source, msg, time.time_ns(), now, .01, 1)
            assert not gate.armed and not gate.conflict_until
            io.sending, io.accepted_at = False, now
            io.handle = NS(cancel_goal_async=lambda: None)
            io.velocity(source, msg, time.time_ns(), now+.01, .02, 1)
            assert not gate.armed
            io.velocity(source, msg, time.time_ns(), now+.02, .01, 1)
            assert gate.velocity == (speed, 0.)
            invalid = [(other, speed, 0.), (source, -speed, 0.)]
            if not path:
                invalid.append((source, speed, .1))
            elif speed < 0:
                invalid.extend([(source, -.11, 0.), (source, 0., .1)])
            for topic, linear, angular in invalid:
                io.gate = copy(gate)
                msg.linear.x, msg.angular.z = linear, angular
                io.velocity(topic, msg, time.time_ns(), now+.05, .01, 1)
                assert io.gate.paused and io.gate.reason == 'Other velocity source'
            io.gate = gate
            s.stop('paused', 'Operator pause', now+.06)
            assert io.cancel_sent and not gate.armed
    print('PASS straight moves and path following discard early commands and reject conflicting motion.')


def main():
    if (set(os.listdir('/sys/class/net')) != {'lo'} or Path('/dev/ttyAMA0').exists()
            or os.getenv('UGV_ISOLATED_TEST') != '1'):
        raise SystemExit('Use a disposable container with --network none and no rover devices')
    import rclpy
    from rclpy.action import ActionServer, CancelResponse
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.task import Future
    from geometry_msgs.msg import Twist, TransformStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from nav2_msgs.action import NavigateToPose
    from ugv_bringup.mission_transport import VERSION
    frames = []
    uart = NS(in_waiting=0, write=frames.append, close=lambda: None)
    with patch.dict(sys.modules, serial=NS(Serial=lambda *a, **kw: uart, SerialException=OSError)):
        from ugv_bringup import serial_bridge
    rclpy.init(args=['--ros-args','-p','drive_mode:=mission'])
    power = NS(sample=(0., None), stop=threading.Event())
    with patch.object(serial_bridge, 'PowerMonitor', return_value=power):
        bridge = serial_bridge.UGVSerialBridge()
    runtime = bridge.mission
    controller = Node('controller_server')
    executor = SingleThreadedExecutor()
    executor.add_node(controller)
    executor.add_node(bridge)
    odom = controller.create_publisher(Odometry, '/odometry/filtered', 1)
    velocity = controller.create_publisher(Twist, '/drive/nav2', 1)
    plans = controller.create_publisher(NavPath, '/plan', 1)
    goals, pending, cancels = [], [], []
    grid = controller.create_publisher(OccupancyGrid, '/map', QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    floor = OccupancyGrid()
    floor.header.frame_id = 'map'
    floor.info.resolution = .1
    floor.info.width, floor.info.height = 61, 31
    floor.info.origin.position.x, floor.info.origin.position.y = -3.05, -1.55
    floor.info.origin.orientation.w = 1.
    floor.data = ([-1]*4 + [0]*53 + [-1]*4)*31
    last_grid = 0.

    async def execute(handle):
        goals.append(handle.request.pose)
        wait = Future(executor=executor)
        pending.append(wait)
        feedback = NavigateToPose.Feedback()
        feedback.distance_remaining = 1.25
        handle.publish_feedback(feedback)
        outcome = await wait
        if outcome == 'success':
            handle.succeed()
        elif outcome == 'abort':
            handle.abort()
        else:
            handle.canceled()
        return NavigateToPose.Result()

    def cancel(handle):
        cancels.append(handle)
        return CancelResponse.ACCEPT

    server = ActionServer(controller, NavigateToPose, 'navigate_to_pose', execute, cancel_callback=cancel)
    # Exercise the installed relay over local pipes without a network.
    def attach():
        process = subprocess.Popen([sys.executable, '-Bu', '-m', 'ugv_bringup.mission_relay'],
                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE)
        process.stdin.write(json.dumps(dict(version=VERSION, action='hello', owner='a'*32, resume=False)).encode()+b"\n")
        process.stdin.flush()
        os.set_blocking(process.stdout.fileno(), False)
        return process

    peer = attach()
    status = {}
    position = 0.
    publish = False

    def send(action, **fields):
        peer.stdin.write(json.dumps(dict(action=action, version=VERSION, ticket=status['ticket'],
                                  revision=status['revision'], epoch=status['epoch'], **fields)).encode()+b"\n")
        peer.stdin.flush()

    def until(check, timeout=5.):
        nonlocal last_grid
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            now = time.monotonic()
            power.sample = (now, 0)
            g = bridge.gate
            for k, v in dict(chassis=12., moving=False, laser_front=True, laser_rear=True,
                             sonar_front=True, front=2., rear=2., left_sonar=2., right_sonar=2.).items():
                g.sample(k, v, now)
            stamp = bridge.get_clock().now().to_msg()
            if runtime.supervisor.survey and now-last_grid >= .25:
                floor.header.stamp = stamp
                grid.publish(floor)
                last_grid = now
            m = Odometry()
            m.header.stamp = stamp
            m.pose.pose.position.x = position
            m.pose.pose.orientation.w = 1.
            odom.publish(m)
            tr = TransformStamped()
            tr.header.frame_id, tr.child_frame_id = 'map', 'base_link'
            tr.header.stamp = stamp
            tr.transform.rotation.w = 1.
            runtime.tf.set_transform(tr, 'test')
            if publish:
                msg = Twist()
                msg.linear.x = .15
                velocity.publish(msg)
            for _ in range(8):
                executor.spin_once(timeout_sec=.001)
            try:
                line = peer.stdout.readline() if peer else None
                if not line:
                    raise BlockingIOError
                status.update(json.loads(line))
                assert not status['error'], status
                send('heartbeat')
            except BlockingIOError:
                pass
            if check():
                return
            time.sleep(.007)
        raise AssertionError((status, runtime.supervisor.state, runtime.gate.reason, len(goals), len(cancels)))

    try:
        until(lambda: status.get('state') == 'idle' and not status['inhibit'])
        assert not bridge.gate.armed
        assert runtime.can_save_map(time.monotonic())
        runtime.slam['mode'] = 'localize'
        assert not runtime.can_save_map(time.monotonic())
        runtime.slam['mode'] = 'continue'
        send('stage', plan=dict(radio='supervised', failure='pause',
                                steps=[['G',1.,2.,90.], ['D',.5], ['G',0.,0.]]))
        until(lambda: status['state'] == 'ready' and not status['inhibit'])
        assert not goals and not bridge.gate.armed
        send('start')
        until(lambda: len(goals)==1 and runtime.handle is not None)
        first = goals[0]
        assert first.header.frame_id == 'map' and first.pose.position.y == 2.
        assert math.isclose(first.pose.orientation.z, -math.sqrt(.5))
        publish = True
        until(lambda: bridge.ramped_linear > 0. and status['state']=='running')
        assert not runtime.can_save_map(time.monotonic())
        send('manual')
        until(lambda: len(cancels)==1 and status.get('switching')=='manual')
        assert not bridge.gate.armed and bridge.ramped_linear == 0.
        publish = False
        assert not runtime.gate.manual
        pending[0].set_result('cancel')
        until(lambda: status['mode']=='manual' and status['drive']['ready'])
        assert not status['drive']['armed'] and status['state']=='paused'
        assert runtime.can_save_map(time.monotonic())
        send('drive', intent='ARM')
        until(lambda: status['drive']['armed'])
        assert not runtime.can_save_map(time.monotonic())
        send('drive', intent='W')
        until(lambda: bridge.ramped_linear > 0.)
        send('mission')
        until(lambda: status.get('switching')=='mission')
        assert bridge.ramped_linear == 0. and not runtime.gate.armed
        until(lambda: status['mode']=='mission' and not status['inhibit'])
        assert status['state']=='paused' and len(goals)==1
        send('resume')
        until(lambda: len(goals)==2)
        assert goals[0].pose == goals[1].pose
        pending[1].set_result('success')
        until(lambda: bridge.ramped_linear > 0. and bridge.gate.owner == 'drive/mission')
        position = .51
        until(lambda: len(goals)==3)
        pending[2].set_result('abort')
        until(lambda: status['state']=='paused' and status['step']==3)
        assert not bridge.gate.armed and status['reason']=='Nav2 aborted', status
        send('abort')
        until(lambda: status['state']=='aborted')
        assert not bridge.gate.armed and frames
        for radio in ('supervised', 'independent'):
            send('stage', plan=dict(radio=radio, failure='pause', steps=[['P',.4],['W',0]]))
            until(lambda: status['state']=='ready')
            send('start')
            until(lambda: status['state']=='running')
            peer.stdin.close()
            peer.wait(timeout=2)
            peer = None
            expected = 'paused' if radio=='supervised' else 'waiting'
            until(lambda: runtime.supervisor.state==expected)
            peer = attach()
            until(lambda: status['state']==expected)
            assert status['plan']['radio']==radio
            send('abort')
            until(lambda: status['state']=='aborted')
        # No ComputePathToPose or BackUp server exists here. A fresh map
        # should yield two distinct G attempts, then a supervised G 0 0.
        first = len(goals)
        send('explore', radio='supervised')
        until(lambda: len(goals) == first+1)
        assert goals[-1].pose.position.x > 2.
        pending[-1].set_result('abort')
        until(lambda: len(goals) == first+2)
        assert goals[-1].pose.position.x < -2.
        pending[-1].set_result('abort')
        until(lambda: len(goals) == first+3)
        assert goals[-1].pose.position.x == goals[-1].pose.position.y == 0.
        pending[-1].set_result('abort')
        until(lambda: status['state']=='paused')
        assert 'Return to origin failed' in status['reason']
        assert not bridge.gate.armed and status['survey']['coverage'] == 'incomplete'
        send('resume')
        until(lambda: len(goals) == first+4)
        assert goals[-1].pose == goals[-2].pose
        pending[-1].set_result('success')
        until(lambda: status['state']=='completed')
        assert 'Coverage incomplete' in status['reason'] and status['survey']['legs'] == 0
        assert not bridge.gate.armed and runtime.can_save_map(time.monotonic())
        print('PASS alternative viewpoint, incomplete coverage and explicit return retry.')
        # A disconnect during the first goal must allow the next viewpoint
        # and the entire return, including the final stop, without a relay.
        first = len(goals)
        send('explore', radio='independent')
        until(lambda: len(goals) == first+1 and status['state'] == 'running')
        revision = status['revision']
        peer.stdin.close()
        peer.wait(timeout=2)
        peer = None
        until(lambda: runtime.transport.peer is None)
        pending[-1].set_result('abort')
        until(lambda: len(goals) == first+2)
        assert goals[-1].pose.position.x < -2.
        pending[-1].set_result('success')
        until(lambda: len(goals) == first+3)
        assert goals[-1].pose.position.x == goals[-1].pose.position.y == 0.
        pending[-1].set_result('success')
        until(lambda: runtime.supervisor.state == 'completed')
        assert not bridge.gate.armed
        peer = attach()
        until(lambda: status['state'] == 'completed')
        assert status['revision'] == revision and status['survey']['radio'] == 'independent'
        assert status['survey']['legs'] == 1 and status['survey']['coverage'] == 'incomplete'
        assert 'Returned to origin' in status['reason'] and len(goals) == first+3
        print('PASS Independent Explore completed with the relay closed and reported on reconnect.')
        # The requested viewpoint is clear. An ordinary planner update
        # approaches within 22 cm of unknown floor on the way there.
        first, cancelled = len(goals), len(cancels)
        send('explore', radio='supervised')
        until(lambda: len(goals) == first+1 and runtime.handle is not None)
        publish = True
        until(lambda: bridge.ramped_linear > 0.)
        publish = False
        path = NavPath(poses=[runtime.waypoint(2.43, 0., 0.), goals[-1]])
        path.header = path.poses[0].header
        plans.publish(path)
        until(lambda: len(cancels) == cancelled+1)
        assert not bridge.gate.armed and bridge.ramped_linear == 0.
        pending[-1].set_result('cancel')
        until(lambda: status['state'] == 'paused')
        assert 'Plan below minimum' in status['reason'] and len(goals) == first+1
        assert not bridge.gate.armed and not runtime.nav_busy
        print('PASS ordinary Explore plan veto, brake and terminal cancellation.')
        check_command_ownership(runtime)
        print('PASS Jazzy · staged idle, Nav2 goal/velocity, takeover, terminal cancellation, manual drive, return, '
              'resume, EKF step, failed goal held, explicit abort, both relay reconnect modes, fake UART only')
    finally:
        if peer:
            peer.stdin.close()
            peer.wait(timeout=2)
        server.destroy()
        executor.shutdown()
        bridge.shutdown()
        bridge.destroy_node()
        controller.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
