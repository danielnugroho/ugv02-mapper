"""Jazzy integration check. Run only inside a network-isolated test container.

Use a fake UART, Pi health, EKF and NavigateToPose server. Keep the real
bridge timer, ROS messages, action client, drive checks and operator socket.
"""
import json
import math
import os
from pathlib import Path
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
    from rclpy.action import ActionServer, CancelResponse
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.task import Future
    from geometry_msgs.msg import Twist, TransformStamped
    from nav_msgs.msg import Odometry
    from nav2_msgs.action import NavigateToPose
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
    goals, pending, cancels = [], [], []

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
        process.stdin.write(json.dumps(dict(version=2, action='hello', owner='a'*32, resume=False)).encode()+b"\n")
        process.stdin.flush()
        os.set_blocking(process.stdout.fileno(), False)
        return process

    peer = attach()
    status = {}
    position = 0.
    publish = False

    def send(action, **fields):
        peer.stdin.write(json.dumps(dict(action=action, version=2, ticket=status['ticket'],
                                  revision=status['revision'], epoch=status['epoch'], **fields)).encode()+b"\n")
        peer.stdin.flush()

    def until(check, timeout=5.):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            now = time.monotonic()
            power.sample = (now, 0)
            g = bridge.gate
            for k, v in dict(chassis=12., moving=False, laser_front=True, laser_rear=True,
                             sonar_front=True, front=2., rear=2., left_sonar=2., right_sonar=2.).items():
                g.sample(k, v, now)
            stamp = bridge.get_clock().now().to_msg()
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
