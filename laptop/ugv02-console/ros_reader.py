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


def delay_ms(stamp, now_ns):
    # Use the same Pi ROS clock as the publishers, before SSH and rendering.
    ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    if 0 < ns <= now_ns:
        return round((now_ns - ns) / 1_000_000, 1)


class SlamStats:
    """Summarise callbacks before the observer coalesces them for display."""
    def __init__(self, now):
        self.start = self.since = now
        self.scan_count = self.pose_count = self.poses = 0
        self.scan_ms = self.pose_ms = self.peak_ms = None
        self.last_pose = self.last_map = self.interval = None
        self.projections = self.fallbacks = self.tf_misses = 0
        self.warnings = 0
        self.queue_max = self.queue_peak = None

    def scan(self, delay):
        self.scan_count += 1
        self.scan_ms = delay

    def correction(self, now, delay):
        self.poses += 1
        self.pose_count += 1
        self.last_pose = now
        self.pose_ms = delay
        if delay is not None:
            self.peak_ms = max(self.peak_ms or 0, delay)

    def grid(self, now):
        if self.last_map is not None:
            self.interval = round(now - self.last_map, 3)
        self.last_map = now

    def warning(self, msg):
        # The sync mapper only reports a depth when more than ten scans
        # remain. Silence is not evidence that the queue is empty.
        prefix = 'Queue size has grown to: '
        if msg.name != 'slam_toolbox' or not msg.msg.startswith(prefix):
            return
        try:
            depth = int(msg.msg[len(prefix):].partition('.')[0])
        except ValueError:
            return
        if depth > 10:
            self.warnings += 1
            self.queue_max = max(self.queue_max or 0, depth)
            self.queue_peak = max(self.queue_peak or 0, depth)

    def project(self, lookup, frame, source, stamp):
        t = lookup(frame, source, stamp)
        if t is None:
            t = lookup(frame, source)
            if frame == 'map':
                if t is None:
                    self.tf_misses += 1
                else:
                    self.fallbacks += 1
        if frame == 'map' and t is not None:
            self.projections += 1
        return t

    def sample(self, now):
        dt = now - self.since
        if dt < 1:
            return None
        result = dict(
            observer_s=round(now - self.start, 3), window_s=round(dt, 3),
            scan_hz=round(self.scan_count / dt, 2), scan_ms=self.scan_ms,
            pose_hz=round(self.pose_count / dt, 2), pose_ms=self.pose_ms,
            pose_peak_ms=self.peak_ms, poses=self.poses,
            pose_gap_s=round(now - self.last_pose, 2) if self.last_pose is not None else None,
            map_interval_s=self.interval if self.last_map is not None and now-self.last_map < 10 else None,
            map_projections=self.projections, tf_fallbacks=self.fallbacks, tf_misses=self.tf_misses,
            queue_warnings=self.warnings, queue_max=self.queue_max, queue_peak=self.queue_peak)
        self.since = now
        self.scan_count = self.pose_count = 0
        self.scan_ms = self.pose_ms = self.peak_ms = self.queue_max = None
        return result


def main():
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener, TransformException
    from nav_msgs.msg import Odometry, OccupancyGrid
    from sensor_msgs.msg import LaserScan, Imu
    from std_msgs.msg import Bool, Float32, String
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from rcl_interfaces.msg import Log
    rclpy.init(args=[])
    node = rclpy.create_node('ugv_console_observer_'+str(os.getpid()), enable_rosout=False,
                             start_parameter_services=False)
    tf = Buffer()
    listener = TransformListener(tf, node)
    pending = {}
    last_scan = None
    last_map = None
    last_graph = -10
    min_range = 0.
    next_send = 0
    heartbeat = time.monotonic()
    stats = SlamStats(heartbeat)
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
        def cb(m):
            put(name + '_flags', [1, m.data])
        return cb

    def drive_state(m):
        nonlocal min_range
        try:
            data = json.loads(m.data)
            if isinstance(data, dict):
                put('drive_state', data)
                protection = data.get('protection')
                if isinstance(protection, dict):
                    minimum = protection.get('lidar_min_range')
                    if type(minimum) in (float, int) and 0 < minimum < 1000:
                        min_range = minimum
        except ValueError:
            pass

    def frontiers(m):
        try:
            if len(m.data) <= 200000:
                data = json.loads(m.data)
                if isinstance(data, dict):
                    put('frontiers', data)
        except ValueError:
            pass

    def distance(name):
        def cb(m):
            if 0 < m.data < 1000:
                # Round only for display so the threshold comparison uses the raw range.
                put(name, m.data)
        return cb

    def scan(m):
        nonlocal last_scan
        stats.scan(delay_ms(m.header.stamp, node.get_clock().now().nanoseconds))
        last_scan = m

    def correction(m):
        if m.header.frame_id.lstrip('/') == 'map':
            stats.correction(time.monotonic(), delay_ms(m.header.stamp, node.get_clock().now().nanoseconds))

    def grid(m):
        nonlocal last_map
        if m.header.frame_id.lstrip('/') == 'map':
            stats.grid(time.monotonic())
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
    sub('/safety/drive_state', String, drive_state)
    sub('/ugv/frontiers', String, frontiers)
    for topic in ('/cmd_vel', '/drive/mission', '/drive/nav2', '/drive/behavior'):
        sub(topic, Twist, lambda m: put('cmd', [m.linear.x, m.angular.z]))
    for name in ('front', 'left', 'rear', 'right'):
        sub('/safety/min_'+name+'_dist', Float32, distance(name))
    for name in ('left', 'right'):
        sub('/safety/dist_'+name, Float32, distance('sonar_'+name))
    for name in ('front', 'rear'):
        sub('/safety/'+name+'_clear', Bool, clearance(name))
    sub('/scan', LaserScan, scan)
    sub('/pose', PoseWithCovarianceStamped, correction)
    sub('/rosout', Log, stats.warning)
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
                    put('grid_stamp', Time.from_msg(m.header.stamp).nanoseconds)
                    put('grid', [info.width, info.height, info.resolution, o.position.x, o.position.y,
                                 yaw(o.orientation), b64encode(zlib.compress(m.data.tobytes(), 2)).decode()])
            if last_scan is not None:
                s, last_scan = last_scan, None
                # Project the scanner's own frame using the actual static URDF transform.
                # Prefer time-aligned map points. The map view will never overlay another frame.
                source = s.header.frame_id.lstrip('/')
                frame = 'map' if mp else 'odom'
                t = stats.project(pose, frame, source, Time.from_msg(s.header.stamp))
                if not t:
                    frame, t = 'base_link', pose('base_link', source)
                if t:
                    points = []
                    for i, r in enumerate(s.ranges):
                        if isfinite(r) and max(min_range, s.range_min) <= r <= s.range_max:
                            a = s.angle_min + s.angle_increment*i + t[2]
                            points += [round(t[0]+r*cos(a), 3), round(t[1]+r*sin(a), 3)]
                    if points:
                        put('scan', [frame, points])
            sample = stats.sample(now)
            if sample is not None and (stats.last_map is not None or stats.poses or stats.warnings):
                put('slam', sample)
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
