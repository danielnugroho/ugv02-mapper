"""ROS adapter for the shared console modes of the serial bridge.

The bridge's existing single-threaded executor owns all transitions. There
are no sleeps, spin-until-complete calls or blocking action waits here.
"""
import math
import os
import time

from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus, GoalStatusArray
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, TransformException

from .drive_policy import SENSORS
from .mission_recovery import scan_clearance
from .mission_supervisor import Supervisor
from .mission_transport import MissionSocket
from .utils import constants as c
from .utils.math_helpers import euler_to_quaternion, yaw_from_quaternion


class MissionRuntime:
    def __init__(self, node):
        self.node, self.gate = node, node.gate
        self.pose = self.odom_time = None
        self.handle = self.remaining = self.result = None
        self.sending = self.cancelling = self.cancel_sent = False
        self.accepted_at = 0.
        self.nav_error = ''
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.odom = node.create_subscription(Odometry, c.TOPIC_ODOM_FILTERED, self.on_odom, 1)
        self.scan = node.create_subscription(LaserScan, c.TOPIC_SCAN, self.on_scan, qos_profile_sensor_data)
        self.recovery_tree = os.path.join(get_package_share_directory('ugv_bringup'),
                                          'config', 'ugv02_supervised_goal.xml')
        self.client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self.foreign = set()
        self.motion_actions = set()
        self.action_status = [
            node.create_subscription(GoalStatusArray, action+'/_action/status',
                                     self.watch_goals(action), qos_profile_action_status_default)
            for action in ('navigate_to_pose', 'navigate_through_poses', 'follow_path', 'backup', 'spin')]
        self.supervisor = Supervisor(self, 'manual' if self.gate.manual else 'mission')
        self.transport = MissionSocket(self.supervisor)

    def watch_goals(self, action):
        def observe(msg):
            active = {bytes(s.goal_info.goal_id.uuid) for s in msg.status_list
                      if s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                                      GoalStatus.STATUS_CANCELING)}
            if action in ('follow_path', 'backup', 'spin'):
                # A navigator may report a terminal result while its child
                # action is still cancelling. Wait for both before handover.
                if active:
                    self.motion_actions.add(action)
                else:
                    self.motion_actions.discard(action)
                return
            if action == 'navigate_to_pose':
                if self.handle:
                    active.discard(bytes(self.handle.goal_id.uuid))
                elif self.sending:
                    # The status sample can precede the acceptance callback.
                    self.pending_ids = active
                    return
            if active:
                self.foreign.add(action)
                self.gate.conflict(time.monotonic())
            else:
                self.foreign.discard(action)
        return observe

    def on_scan(self, msg):
        if not self.supervisor.recovery:
            return
        stamp = Time.from_msg(msg.header.stamp)
        age = (self.node.get_clock().now().nanoseconds - stamp.nanoseconds)/1e9
        front, rear = scan_clearance(msg) if 0 <= age <= SENSORS else (None, None)
        now = time.monotonic()
        self.gate.sample('recovery_front', front, now, age)
        self.gate.sample('recovery_rear', rear, now, age)

    def on_odom(self, msg):
        pose = msg.pose.pose
        xy = pose.position
        q = pose.orientation
        stamp = Time.from_msg(msg.header.stamp)
        age = (self.node.get_clock().now().nanoseconds - stamp.nanoseconds)/1e9
        if (not -.1 <= age <= SENSORS or not all(math.isfinite(v) for v in (xy.x, xy.y))
                or not .98 < q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w < 1.02):
            self.odom_time = None
            return
        self.pose = (xy.x, xy.y, yaw_from_quaternion(q))
        self.odom_time = time.monotonic() - max(0., age)

    def map_yaw(self):
        try:
            tr = self.tf.lookup_transform(c.FRAME_MAP, c.FRAME_BASE_LINK, Time())
        except TransformException:
            return None
        age = (self.node.get_clock().now().nanoseconds - Time.from_msg(tr.header.stamp).nanoseconds)/1e9
        if -.2 <= age < 1.0:
            yaw = yaw_from_quaternion(tr.transform.rotation)
            if math.isfinite(yaw):
                return yaw
        return None

    @property
    def nav_busy(self):
        return self.sending or self.handle is not None or bool(self.nav_error or self.motion_actions)

    def still(self, now):
        return not self.gate.ramp_direction and self.gate.get('moving', now) is False

    def can_recover(self, now):
        g = self.gate
        return (self.handle is not None and not self.cancelling and g.owner == 'drive/nav2'
                and g.paused and g.reason == 'Front blocked' and g.rear_ok
                and not self.fault(True, now, check_pause=False))

    def fault(self, nav, now, *, check_pause=True):
        g = self.gate
        g.check(now)
        if self.foreign:
            return 'Another Nav2 goal is active'
        if check_pause and g.paused:
            return g.reason or 'Protective stop'
        why = g.fault(now)
        if why:
            return why
        if self.odom_time is None or not 0 <= now-self.odom_time <= SENSORS:
            return 'Waiting for fresh EKF odometry'
        if nav:
            if self.nav_error:
                return self.nav_error
            if not self.client.server_is_ready():
                return 'Waiting for Nav2 action server'
            if self.map_yaw() is None:
                return 'Waiting for map to base_link transform'
        return ''

    def ready(self, nav, now):
        if self.nav_busy:
            return self.nav_error or 'Waiting for previous Nav2 goal'
        if not self.still(now):
            return 'Waiting for standstill'
        return self.fault(nav, now)

    def drive(self, linear, angular, now):
        self.gate.ros_command('drive/mission', linear, angular, time.time_ns(), now, 0.)

    def coast(self, now):
        if self.gate.armed and not self.gate.paused and self.gate.owner == 'drive/mission':
            self.drive(0., 0., now)

    def brake(self):
        g = self.gate
        g.lock('')
        g.owner = None
        g.motion_until.clear()
        g.reset_stamp = time.time_ns()
        g.inputs.pop('moving', None)
        self.node.stop_wheels()
        g.track_ramp(0., 0.)

    def velocity(self, source, msg, stamp, now, age, writers):
        """Accept only the installed Nav2 servers during an accepted goal."""
        if self.gate.manual:
            # Keep the original manual conflict rule for all ROS writers,
            # including idle teleop publishers sending zeros.
            self.gate.ros_command(source, msg.linear.x, msg.angular.z, stamp, now, age, writers)
            return
        s = self.supervisor
        permitted = (s.mode == 'mission' and not s.switching and s.state == 'running' and s.nav_sent and self.handle is not None
                     and not self.cancelling and not self.nav_error)
        names = {'drive/nav2':'controller_server', 'drive/behavior':'behavior_server'}
        valid = False
        # The controller may publish until its cancellation completes. Drop
        # only verified in-flight output, never transfer it to the retreat.
        draining = (s.recovery is not None and self.cancelling and self.nav_busy
                    and source == 'drive/nav2')
        if (permitted or draining) and source in names and writers == 1:
            endpoints = self.node.get_publishers_info_by_topic(source)
            valid = bool(endpoints) and all(
                e.node_name == names[source] and e.node_namespace == self.node.get_namespace()
                for e in endpoints)
        if valid and draining:
            return
        if not valid or (source == 'drive/behavior' and s.plan and s.plan.get('recovery')):
            if msg.linear.x or msg.angular.z:
                self.gate.conflict(now)
            return
        if age < 0 or now-age < self.accepted_at:
            return
        self.gate.ros_command(source, msg.linear.x, msg.angular.z, stamp, now, age, writers)

    def navigate(self, x, y, bearing):
        if self.nav_busy or not self.client.server_is_ready():
            return False
        yaw = self.map_yaw() if bearing is None else -math.radians(bearing)
        if yaw is None:
            return False
        goal = NavigateToPose.Goal()
        if self.supervisor.plan.get('recovery') == 'auto':
            goal.behavior_tree = self.recovery_tree
        goal.pose.header.frame_id = c.FRAME_MAP
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation = euler_to_quaternion(0., 0., yaw)
        self.result = self.remaining = None
        self.pending_ids = set()
        self.sending = True
        self.cancelling = self.cancel_sent = False
        try:
            future = self.client.send_goal_async(goal, feedback_callback=self.feedback)
            future.add_done_callback(self.accepted)
        except Exception as exc:
            self.uncertain(exc)
        return True

    def feedback(self, msg):
        if self.handle and msg.goal_id == self.handle.goal_id:
            distance = msg.feedback.distance_remaining
            self.remaining = distance if math.isfinite(distance) else None

    def uncertain(self, exc):
        # A transport exception is not proof that the action has ended.
        self.nav_error = 'Nav2 state unknown. Verify standstill and restart the session.'
        self.node.get_logger().error(f'{self.nav_error} {exc}')
        self.brake()

    def accepted(self, future):
        try:
            handle = future.result()
            self.sending = False
            self.pending_ids.discard(bytes(handle.goal_id.uuid))
            if self.pending_ids:
                self.foreign.add('navigate_to_pose')
            if not handle.accepted:
                self.result = 'Nav2 rejected the goal'
                return
            self.handle = handle
            self.accepted_at = time.monotonic()
            handle.get_result_async().add_done_callback(self.finished)
            if self.cancelling:
                self.cancel()
        except Exception as exc:
            self.uncertain(exc)

    def finished(self, future):
        try:
            status = future.result().status
            if status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                              GoalStatus.STATUS_ABORTED):
                raise RuntimeError('No terminal action status')
            self.result = {GoalStatus.STATUS_SUCCEEDED:'success',
                           GoalStatus.STATUS_CANCELED:'Nav2 cancelled',
                           GoalStatus.STATUS_ABORTED:'Nav2 aborted'}[status]
            self.handle = None
            self.remaining = None
        except Exception as exc:
            self.uncertain(exc)

    def cancel(self):
        self.cancelling = True
        if self.handle and not self.cancel_sent:
            self.cancel_sent = True
            try:
                self.handle.cancel_goal_async()
            except Exception as exc:
                self.uncertain(exc)

    def update(self, now):
        if self.gate.manual and (self.foreign or self.motion_actions):
            self.gate.conflict(now)
        self.transport.poll(now)
        self.supervisor.tick(now)
        self.transport.report(now)

    def close(self):
        self.brake()
        self.cancel()
        self.transport.close()
