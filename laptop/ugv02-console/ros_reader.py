"""Container-local ROS 2 Jazzy observer. Only subscriptions, no motion publisher or action client."""
from base64 import b64encode
from math import atan2, cos, sin, isfinite, degrees
import json
import os
import select
import time
import zlib


def yaw(q):
    return atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def chassis(data):
    t = json.loads(data)
    if not isinstance(t, dict) or not any(k in t for k in ('v', 'odl', 'odr')):
        return None
    v = float(t.get('v') or 0)
    if v > 100:
        v /= 100
    out = {k: t.get(k) for k in ('L', 'R', 'odl', 'odr') if isinstance(t.get(k), (float, int))}
    if 0 < v < 30:
        out['v'] = v
    if t.get('mx') or t.get('my'):
        out['heading'] = degrees(atan2(t.get('my', 0), t.get('mx', 0))) % 360
    return out


def main():
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener, TransformException
    from nav_msgs.msg import Odometry, OccupancyGrid
    from sensor_msgs.msg import LaserScan, Imu
    from std_msgs.msg import Bool, Float32, String
    from geometry_msgs.msg import Twist
    rclpy.init(args=[])
    node = rclpy.create_node('ugv_console_observer_'+str(os.getpid()), enable_rosout=False,
                             start_parameter_services=False)
    tf = Buffer()
    listener = TransformListener(tf, node)
    pending = {}
    flags = {'front': {}, 'rear': {}}
    last_scan = None
    last_map = None
    last_graph = -10
    next_send = 0
    heartbeat = time.monotonic()
    def put(key, value):
        pending[key] = value

    def sub(topic, cls, cb, qos=qos_profile_sensor_data):
        node.create_subscription(cls, topic, cb, qos)

    def telemetry(m):
        try:
            data = chassis(m.data)
            if data:
                put('telemetry', data)
        except (ValueError, TypeError, OverflowError):
            pass

    def odom(name):
        def cb(m):
            p, t = m.pose.pose, m.twist.twist
            vs = [p.position.x, p.position.y, yaw(p.orientation), t.linear.x, t.angular.z]
            if all(map(isfinite, vs)):
                put(name, vs)
        return cb

    def clearance(name):
        def cb(m, info):
            gid = info.get('publisher_gid') if isinstance(info, dict) else getattr(info, 'publisher_gid', None)
            bucket = bytes(gid) if gid is not None else b''
            flags[name][bucket] = (time.monotonic(), m.data)
            if not m.data:
                flags[name]['recent_block'] = (time.monotonic(), False)
        return cb

    def distance(name):
        def cb(m):
            if 0 < m.data < 1000:
                put(name, round(m.data, 3))
        return cb

    def scan(m):
        nonlocal last_scan
        last_scan = m

    def grid(m):
        nonlocal last_map
        last_map = m

    def pose(target, source, at=None):
        try:
            result = tf.lookup_transform(target, source, Time() if at is None else at)
            stamp = Time.from_msg(result.header.stamp)
            if stamp.nanoseconds and abs(node.get_clock().now().nanoseconds-stamp.nanoseconds) > 1500000000:
                return None
            t = result.transform
            return [t.translation.x, t.translation.y, yaw(t.rotation), t.translation.z]
        except (TransformException, ValueError):
            return None

    sub('/ugv/telemetry', String, telemetry)
    sub('/odometry/filtered', Odometry, odom('ekf'))
    sub('/odom', Odometry, odom('wheel'))
    sub('/imu/healthy', Bool, lambda m: put('imu_ok', m.data))
    sub('/imu/data', Imu, lambda m: put('imu', [m.angular_velocity.z, m.linear_acceleration.z]))
    sub('/cmd_vel', Twist, lambda m: put('cmd', [m.linear.x, m.angular.z]))
    for name in ('front', 'left', 'rear', 'right'):
        sub('/safety/min_'+name+'_dist', Float32, distance(name))
    for name in ('left', 'right'):
        sub('/safety/dist_'+name, Float32, distance('sonar_'+name))
    for name in ('front', 'rear'):
        sub('/safety/'+name+'_clear', Bool, clearance(name))
    sub('/scan', LaserScan, scan)
    sub('/map', OccupancyGrid, grid, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.04)
            now = time.monotonic()
            if now < next_send:
                continue
            next_send = now + .20
            # Docker can retain exec processes after the SSH transport dies.
            # The client must keep this pipe open and send periodic heartbeats.
            if select.select([0], [], [], 0)[0]:
                if not os.read(0, 4096):
                    break
                heartbeat = now
            if now-heartbeat > 10:
                break
            put('sent', time.time())
            if now - last_graph > 2:
                last_graph = now
                put('graph', sorted(set(node.get_node_names()) & {
                    'slam_toolbox', 'bt_navigator', 'ekf_filter_node', 'sllidar_node', 'ugv_serial_bridge',
                    'laser_safety', 'virtual_bumper', 'bno085_imu'}))
            for k, sources in flags.items():
                fresh = [v for ts, v in sources.values() if now-ts < .8]
                if fresh:
                    identified = sum(1 for gid, (ts, _) in sources.items()
                                     if gid and isinstance(gid, bytes) and now-ts < .8)
                    put(k+'_flags', [identified, all(fresh)])
            mp = pose('map', 'base_link')
            if mp:
                put('pose', mp)
            if last_map is not None:
                m, last_map = last_map, None
                info = m.info
                size = info.width * info.height
                if (m.header.frame_id.lstrip('/') == 'map' and 0 < size <= 8000000 and
                        len(m.data) == size and 0 < info.resolution < 10):
                    o = info.origin
                    put('grid', [info.width, info.height, info.resolution, o.position.x, o.position.y,
                                 yaw(o.orientation), b64encode(zlib.compress(m.data.tobytes(), 2)).decode()])
            if last_scan is not None:
                s, last_scan = last_scan, None
                # Project the scanner's own frame using the actual static URDF transform.
                # Prefer time-aligned map points. The map view will never overlay another frame.
                source = s.header.frame_id.lstrip('/')
                frame = 'map' if mp else 'odom'
                t = pose(frame, source, Time.from_msg(s.header.stamp)) or pose(frame, source)
                if not t:
                    frame, t = 'base_link', pose('base_link', source)
                if t:
                    points = []
                    for i, r in enumerate(s.ranges):
                        if isfinite(r) and max(.05, s.range_min) <= r <= s.range_max:
                            a = s.angle_min + s.angle_increment*i + t[2]
                            points += [round(t[0]+r*cos(a), 3), round(t[1]+r*sin(a), 3)]
                    if points:
                        put('scan', [frame, points])
            try:
                print(json.dumps(pending, allow_nan=False, separators=(',', ':')), flush=True)
            except ValueError:
                pass
            pending.clear()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    try:
        main()
    except (BrokenPipeError, KeyboardInterrupt):
        pass
