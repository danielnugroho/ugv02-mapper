"""Pi-local map input and isolated grid analysis. Only display hints go over ROS."""
from concurrent.futures import ProcessPoolExecutor
import json
import math
import multiprocessing
import time

from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String

from .frontiers import SETTINGS, detect
from .utils.constants import HARDWARE
from .utils.math_helpers import yaw_from_quaternion


class FrontierObserver:
    def __init__(self, node):
        self.node = node
        self.grid = self.latest = self.job = self.pool = None
        self.source = self.pending = None
        self.mode = ''
        self.settings = SETTINGS.for_radius(HARDWARE.robot_radius)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.sub = node.create_subscription(OccupancyGrid, '/map', self.receive, qos)
        self.publisher = node.create_publisher(String, '/ugv/frontiers', 1)

    def receive(self, msg):
        info = msg.info
        o = info.origin
        q = o.orientation
        stamp = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        age = (self.node.get_clock().now().nanoseconds-stamp)/1e9
        if (msg.header.frame_id.lstrip('/') != 'map' or not 0 < stamp or not -.1 <= age < SETTINGS.map_timeout_s
                or not 0 < info.width*info.height == len(msg.data) <= 8000000
                or max(info.width, info.height) > 8192
                or not .001 <= info.resolution < 1 or not .98 < q.w*q.w+q.z*q.z < 1.02
                or not abs(q.x)+abs(q.y) <= .001 or not all(map(math.isfinite, (o.position.x, o.position.y)))):
            self.latest = self.grid = None
            return
        self.grid = (stamp, time.monotonic()-max(age, 0.), msg)

    @property
    def current(self):
        return self.latest is not None and self.source is self.grid

    @property
    def stamp(self):
        """Original ROS stamp of the analysed grid, independent of delivery time."""
        return self.source[0] if self.source else None

    def update(self, mode, pose, now):
        if mode != self.mode:
            self.mode = mode
            self.latest = self.source = self.pending = None
        if not mode or not self.grid or not pose:
            return
        if self.job and not self.job.done():
            return
        stamp, received, msg = self.grid
        if now-received >= SETTINGS.map_timeout_s:
            return
        try:
            if self.job:
                job, self.job = self.job, None
                if self.pending is self.grid:
                    result = job.result()
                    self.latest = received, result
                    self.source = self.grid
                    # Only the Pi holds the connectivity mask. The laptop can
                    # neither upload a viewpoint nor approve a path.
                    data = dict(stamp=stamp, mode=mode, message=result.message,
                                edges=[[round(x, 3), round(y, 3)] for x,y in result.edges],
                                goals=result.goals[:3])
                    self.publisher.publish(String(data=json.dumps(data, separators=(',', ':'), allow_nan=False)))
            if self.source is self.grid:
                return
            info, origin = msg.info, msg.info.origin
            grid = (info.width, info.height, info.resolution, origin.position.x, origin.position.y,
                    yaw_from_quaternion(origin.orientation), msg.data.tobytes())
            if self.pool is None:
                self.pool = ProcessPoolExecutor(1, mp_context=multiprocessing.get_context('spawn'))
            self.pending = self.grid
            self.job = self.pool.submit(detect, grid, pose, self.settings, mode == 'survey')
        except Exception as exc:
            self.source, self.latest = self.grid, None
            self.node.get_logger().error(f'Frontier preview unavailable: {exc}')

    def close(self):
        if self.pool:
            self.pool.shutdown(wait=False, cancel_futures=True)
