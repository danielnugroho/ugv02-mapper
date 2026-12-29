"""Exercise the installed SLAM nodes, serialization and startup pose using fake scans."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import yaml


def main():
    if (set(os.listdir('/sys/class/net')) != {'lo'} or Path('/dev/ttyAMA0').exists()
            or os.getenv('UGV_ISOLATED_TEST') != '1'):
        raise SystemExit('Use a disposable container with --network none and no rover devices')
    from ament_index_python.packages import get_package_prefix

    program = Path(get_package_prefix('ugv_bringup'))/'lib/ugv_bringup/slam_scan_filter'
    with subprocess.Popen([program, '--ros-args', '--params-file', 'config/rover_params.yaml']) as scan_filter:
        try:
            exercise('--antenna' in sys.argv)
        finally:
            # Give rclpy the same shutdown signal as the SLAM process. Do
            # not let Popen.__exit__ wait forever or hide a failed shutdown.
            scan_filter.send_signal(signal.SIGINT)
            try:
                scan_filter.wait(timeout=6)
            except subprocess.TimeoutExpired:
                scan_filter.kill()
                raise


def exercise(antenna):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from lifecycle_msgs.srv import ChangeState
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
    from tf2_msgs.msg import TFMessage
    from ugv_bringup.frontier_observer import FrontierObserver
    from ugv_bringup.map_store import FOLDER, fingerprints, slam_settings, preview

    rclpy.init()
    node = rclpy.create_node('fake_room')
    observer = FrontierObserver(node)
    scans = node.create_publisher(LaserScan, '/scan', 1)
    drive = node.create_publisher(String, '/safety/drive_state', 1)
    odom = TransformBroadcaster(node)
    laser = StaticTransformBroadcaster(node)
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'base_link', 'laser'
    mount = ET.parse('urdf/ugv02.urdf').find(".//joint[@name='laser_joint']/origin")
    offset, _, height = map(float, mount.get('xyz').split())
    rotation = float(mount.get('rpy').split()[2])
    tf.transform.translation.x, tf.transform.translation.z = offset, height
    tf.transform.rotation.z, tf.transform.rotation.w = math.sin(rotation/2), math.cos(rotation/2)
    tf.header.stamp = node.get_clock().now().to_msg()
    laser.sendTransform(tf)
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = 'odom', 'base_link'
    tf.transform.rotation.w = 1.
    readings = {}
    node.create_subscription(LaserScan, '/scan_slam', lambda m: readings.update(filtered=m), 1)
    node.create_subscription(PoseWithCovarianceStamped, '/pose',
                             lambda m: readings.update(pose=m.pose.pose), 1)
    node.create_subscription(OccupancyGrid, '/map', lambda m: readings.update(grid=m.info), 1)

    def correction(msg):
        for t in msg.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                readings['tf'] = t.transform
    node.create_subscription(TFMessage, '/tf', correction, 5)

    def publish():
        # A synthetic rectangular room, with new odometry starting at zero every time.
        x, y, yaw = start
        x += (distance+offset)*math.cos(yaw)
        y += (distance+offset)*math.sin(yaw)
        stamp = node.get_clock().now().to_msg()
        tf.header.stamp = stamp
        tf.transform.translation.x = distance
        odom.sendTransform(tf)
        drive.publish(String(data=json.dumps(dict(can_save_map=parked))))
        scan = LaserScan(angle_min=-math.pi, angle_max=math.pi, angle_increment=math.pi/180,
                         range_min=.05, range_max=12., scan_time=.1)
        scan.header.stamp, scan.header.frame_id = stamp, 'laser'
        for i in range(361):
            angle = yaw + rotation + math.radians(i-180)
            c, s = math.cos(angle), math.sin(angle)
            scan.ranges.append(min(((3.5 if c > 0 else -1.8)-x)/c if abs(c) > 1e-6 else 10.,
                                   ((2. if s > 0 else -2.5)-y)/s if abs(s) > 1e-6 else 10.))
        # Reproduce the external antenna in raw scanner coordinates.
        if antenna:
            for deg in range(69, 85):
                scan.ranges[180+deg] = .107 if deg < 72 else .07
        scans.publish(scan)

    def wait(condition, timeout=10):
        end = time.monotonic()+timeout
        while not condition():
            if time.monotonic() > end or server.poll() is not None:
                raise AssertionError((choice, server.poll(), readings))
            rclpy.spin_once(node, timeout_sec=.05)

    def snapshot(name):
        with subprocess.Popen([sys.executable, '-m', 'ugv_bringup.map_store'],
                              stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True) as client:
            client.stdin.write(json.dumps(dict(op='save', name=name)))
            client.stdin.close()
            wait(lambda: client.poll() is not None, 24)
            result = json.loads(client.stdout.read())
            if not parked:
                assert 'Park and disarm' in result['error'] and not (FOLDER/name).exists(), result
                return
            assert result == {'saved': name}, result
            assert preview(name)[0] > 1
            print('Saved', name)

    name = 'Test room'
    timer = node.create_timer(.1, publish)
    for mode in ('new', 'continue', 'localize'):
        distance, parked = 0., True
        start = [.9, .08, .4] if mode != 'new' else [0., 0., 0.]
        choice = dict(mode=mode)
        if mode != 'new':
            choice.update(name=name, pose=start)
        executable, params = slam_settings(choice)
        print(executable, params)
        with tempfile.NamedTemporaryFile('w', suffix='.yaml') as f:
            yaml.safe_dump({'slam_toolbox': {'ros__parameters': params}}, f)
            f.flush()
            server = subprocess.Popen(['/opt/ros/jazzy/lib/slam_toolbox/'+executable, '--ros-args',
                                       '-r', '__node:=slam_toolbox', '--params-file',
                                       'config/slam_toolbox_online_sync.yaml', '--params-file', f.name])
            lifecycle = node.create_client(ChangeState, '/slam_toolbox/change_state')
            try:
                wait(lifecycle.service_is_ready)
                readings.clear()
                for transition in (1, 3):
                    request = ChangeState.Request()
                    request.transition.id = transition
                    done = lifecycle.call_async(request)
                    wait(done.done)
                    assert done.result().success
                wait(lambda: 'pose' in readings and 'grid' in readings and 'filtered' in readings)
                filtered = readings['filtered']
                assert filtered.header.frame_id == 'laser' and len(filtered.ranges) == 361
                assert all(math.isnan(filtered.ranges[180+deg]) == antenna for deg in range(69, 85))
                assert math.isfinite(filtered.ranges[180])
                p = readings['pose']
                pose = [p.position.x, p.position.y, 2*math.atan2(p.orientation.z, p.orientation.w)]
                print(mode, 'expected', start, 'received', pose)
                assert all(abs(a-b) < .12 for a, b in zip(pose, start)), pose
                if mode != 'localize':
                    # Each exploration leg needs a newer grid while parked.
                    since = time.monotonic()

                    def fresh_grid():
                        observer.update('survey', tuple(pose), time.monotonic())
                        return observer.current and observer.latest[0] > since

                    wait(fresh_grid)
                    if antenna and mode == 'new':
                        # The first stationary scan has a shadow. It must not
                        # turn into occupied cells or an approved path.
                        assert observer.latest[1].message == 'Unmapped nearby'
                        assert not observer.latest[1].clear(pose)
                    else:
                        assert observer.latest[1].clear(pose)
                parked = False
                if mode == 'new':
                    snapshot('Moving')
                readings.clear()
                for i in range(1, 13 if mode == 'new' else 6):
                    distance = i*.1
                    end = time.monotonic()+.26
                    wait(lambda: time.monotonic() > end)
                parked = True
                wait(lambda: 'pose' in readings and 'tf' in readings and 'grid' in readings)
                tr = readings['tf']
                origin = [tr.translation.x, tr.translation.y, 2*math.atan2(tr.rotation.z, tr.rotation.w)]
                print('After moving', distance, 'm, map to odom is', origin)
                assert all(abs(a-b) < .12 for a, b in zip(origin, start)), origin
                assert readings['pose'].position.x > start[0]+distance*.5
                if mode == 'new':
                    # A short manual pass reveals the floor. Reflections from
                    # earlier poses must not leave an obstacle trail behind.
                    p = readings['pose']
                    pose = [p.position.x, p.position.y, 2*math.atan2(p.orientation.z, p.orientation.w)]
                    since = time.monotonic()
                    wait(fresh_grid)
                    assert observer.latest[1].clear(pose)
                    assert all(observer.latest[1].clear((i*.1, 0.)) for i in range(2, 12))
                    print('Clear mapped route after travel, antenna enabled', antenna)
                    snapshot(name)
                    original = fingerprints(FOLDER/name)
                elif mode == 'continue':
                    snapshot('Extended room')
                if mode != 'new':
                    assert fingerprints(FOLDER/name) == original
            finally:
                node.destroy_client(lifecycle)
                if server.poll() is None:
                    server.send_signal(signal.SIGINT)
                    try:
                        server.wait(6)
                    except subprocess.TimeoutExpired:
                        server.kill()
                        server.wait()
    node.destroy_timer(timer)
    observer.close()
    node.destroy_node()
    rclpy.shutdown()
    print('SLAM round trip passed')


if __name__ == '__main__':
    main()
