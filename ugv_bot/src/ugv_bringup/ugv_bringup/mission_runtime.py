"""ROS adapter for the shared console modes of the serial bridge.

The bridge's existing single-threaded executor owns all transitions. There
are no sleeps, spin-until-complete calls or blocking action waits here.
"""
import json
import math
import os
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import BackUp, ComputePathToPose, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.qos import qos_profile_action_status_default
from tf2_ros import Buffer, TransformListener, TransformException

from .drive_policy import LEASE, NAV2_SERVERS, SENSORS
from .frontier_observer import FrontierObserver
from .frontiers import SETTINGS
from .map_store import SELECTION
from .mission_supervisor import Supervisor
from .mission_transport import MissionSocket
from .utils import constants as c
from .utils.math_helpers import euler_to_quaternion, yaw_from_quaternion


class MissionRuntime:
    def __init__(self, node):
        self.node, self.gate = node, node.gate
        self.slam = json.loads(os.environ[SELECTION]) if SELECTION in os.environ else {'mode': 'new'}
        self.pose = self.odom_time = None
        self.handle = self.remaining = self.result = None
        self.sending = self.cancelling = self.cancel_sent = False
        self.recoveries = 0
        self.accepted_at = 0.
        self.nav_error = ''
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.odom = node.create_subscription(Odometry, c.TOPIC_ODOM_FILTERED, self.on_odom, 1)
        self.client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self.kind = 'navigate_to_pose'
        self.explorer = None
        if self.slam['mode'] in ('new', 'continue'):
            self.explorer = FrontierObserver(node)
            self.planner = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
            self.backup = ActionClient(node, BackUp, 'backup')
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
                if not self.supervisor.survey or not self.supervisor.active:
                    self.foreign.discard(action)
                    return
                # NavigateToPose owns the controller and recovery actions.
                # During a replan, FollowPath can briefly have a pending goal
                # while the previous one is still executing.
                if (self.kind == 'navigate_to_pose' and (self.handle or self.sending)
                        and ((action == 'follow_path' and len(active) <= 2)
                             or (action == 'backup' and len(active) <= 1))):
                    self.foreign.discard(action)
                    return
            if action == self.kind:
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

    def map_pose(self, *, since=None):
        try:
            tr = self.tf.lookup_transform(c.FRAME_MAP, c.FRAME_BASE_LINK, Time())
        except TransformException:
            return None
        age = (self.node.get_clock().now().nanoseconds - Time.from_msg(tr.header.stamp).nanoseconds)/1e9
        if -.2 <= age < 1.0 and (since is None or time.monotonic()-max(age, 0.) >= since):
            yaw = yaw_from_quaternion(tr.transform.rotation)
            pose = tr.transform.translation.x, tr.transform.translation.y, yaw
            if all(map(math.isfinite, pose)):
                return pose
        return None

    def map_yaw(self):
        pose = self.map_pose()
        return pose[2] if pose else None

    def explore_inhibit(self):
        if self.gate.front_blocked:
            return 'Front blocked'
        if self.gate.rear_blocked:
            return 'Rear blocked. Check the way out.'
        if not self.explorer or not self.planner.server_is_ready() or not self.backup.server_is_ready():
            return 'Waiting for Nav2 planner and backup servers'
        return ''

    @property
    def nav_busy(self):
        return self.sending or self.handle is not None or bool(self.nav_error or self.motion_actions)

    @property
    def moving_forward(self):
        return self.gate.velocity[0] > 0 or self.node.ramped_linear > 0

    def still(self, now):
        return not self.gate.ramp_direction and self.gate.get('moving', now) is False

    def can_save_map(self, now):
        s = self.supervisor
        return (self.slam['mode'] in ('new', 'continue') and not self.gate.armed
                and not s.switching and s.state in ('idle', 'ready', 'paused', 'completed', 'aborted')
                and not self.foreign and not self.nav_busy and self.still(now))

    def fault(self, nav, now):
        g = self.gate
        g.check(now)
        if self.foreign:
            return 'Another Nav2 goal is active'
        if g.paused:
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
        exploring = s.survey is not None and s.active and s.mode == 'mission'
        managed = s.mode == 'mission' and not s.switching and not self.nav_error and not self.foreign
        permitted = (managed and s.state == 'running' and s.nav_sent
                     and (self.handle is not None or (exploring and self.sending)) and not self.cancelling)
        linear, angular = msg.linear.x, msg.angular.z
        # A command published by this leg before braking can reach the
        # executor while its cancellation is still pending. Only discard it.
        stopping = (managed and exploring and s.state == 'stopping' and s.after == 'next'
                    and self.handle is not None and self.cancelling and self.cancel_sent and not self.gate.armed)
        fresh = 0 < stamp and 0 <= age < LEASE and now-age >= self.accepted_at
        in_flight = stopping and fresh and stamp < self.gate.reset_stamp
        valid = False
        if (permitted or stopping) and source in NAV2_SERVERS and writers == 1:
            endpoints = self.node.get_publishers_info_by_topic(source)
            valid = bool(endpoints) and all(
                e.node_name == NAV2_SERVERS[source] and e.node_namespace == self.node.get_namespace()
                for e in endpoints)
        if exploring and (linear or angular):
            if self.kind == 'navigate_to_pose' and source == 'drive/behavior':
                # The normal G tree is asking to back up. Never send its
                # velocity to the wheels. Stop the parent first, then let
                # Survey authorise a separate short BackUp on a fresh map.
                if (valid and fresh and self.handle and linear < 0 and math.isfinite(linear)
                        and not angular and not self.gate.key):
                    # Status and feedback may arrive after the first Twist.
                    # Wait for both before acting on another fresh request.
                    if (permitted and self.recoveries and 'backup' in self.motion_actions
                            and stamp > max(self.gate.reset_stamp, self.gate.last_stamp.get(source, 0))):
                        s.survey.backup_requested = True
                    if permitted or (stopping and s.survey.backup_requested):
                        return
                self.gate.conflict(now)
                return
            if s.survey.reverse:
                limit = SETTINGS.reverse_limit(c.HARDWARE)
                # Nav2's action speed is float32. Clamp roundoff before the gate.
                valid = (valid and self.kind == 'backup' and source == 'drive/behavior'
                         and -limit-1e-7 <= linear < 0 and not angular)
                linear = max(linear, -limit)
            else:
                valid = (valid and self.kind == 'navigate_to_pose' and source == 'drive/nav2'
                         and linear > 0 and math.isfinite(linear) and math.isfinite(angular))
            if in_flight and valid and len(endpoints) == (3 if s.survey.reverse else 1):
                return
        if not permitted or not valid:
            if linear or angular:
                self.gate.conflict(now)
            return
        # Drop any command that predates acceptance, including an early
        # publication by an action server. Never apply or queue it.
        if self.handle is None or age < 0 or now-age < self.accepted_at:
            return
        self.gate.ros_command(source, linear, angular, stamp, now, age, writers, managed_nav2=True)

    def navigate(self, x, y, bearing):
        if self.nav_busy or not self.client.server_is_ready():
            return False
        yaw = self.map_yaw() if bearing is None else -math.radians(bearing)
        if yaw is None:
            return False
        goal = NavigateToPose.Goal(pose=self.waypoint(x, y, yaw))
        return self.send_nav(self.client, 'navigate_to_pose', goal)

    def waypoint(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = c.FRAME_MAP
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation = euler_to_quaternion(0., 0., yaw)
        return pose

    def plan_to(self, target):
        if self.nav_busy or not self.planner.server_is_ready():
            return False
        self.planned = ()
        goal = ComputePathToPose.Goal(goal=self.waypoint(*target, 0.), planner_id='GridBased')
        return self.send_nav(self.planner, 'compute_path_to_pose', goal)

    def back_up(self, distance, speed):
        if self.nav_busy or not self.backup.server_is_ready():
            return False
        goal = BackUp.Goal()
        goal.target.x = -float(distance)
        goal.speed = float(speed)
        goal.time_allowance = Duration(seconds=SETTINGS.leg_timeout_s).to_msg()
        return self.send_nav(self.backup, 'backup', goal)

    def send_nav(self, client, kind, goal):
        self.kind = kind
        self.recoveries = 0
        self.result = self.remaining = None
        self.pending_ids = set()
        self.sending = True
        self.cancelling = self.cancel_sent = False
        try:
            future = client.send_goal_async(goal, feedback_callback=self.feedback)
            future.add_done_callback(self.accepted)
        except Exception as exc:
            self.uncertain(exc)
        return True

    def feedback(self, msg):
        if self.handle and msg.goal_id == self.handle.goal_id:
            if self.kind != 'navigate_to_pose':
                return
            self.recoveries = msg.feedback.number_of_recoveries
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
                self.foreign.add(self.kind)
                self.gate.conflict(time.monotonic())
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
            response = future.result()
            status = response.status
            if status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                              GoalStatus.STATUS_ABORTED):
                raise RuntimeError('No terminal action status')
            self.result = {GoalStatus.STATUS_SUCCEEDED:'success',
                           GoalStatus.STATUS_CANCELED:'Nav2 cancelled',
                           GoalStatus.STATUS_ABORTED:'Nav2 aborted'}[status]
            if self.kind == 'compute_path_to_pose':
                if status == GoalStatus.STATUS_SUCCEEDED:
                    path = response.result.path
                    if (path.header.frame_id != c.FRAME_MAP or not 2 <= len(path.poses) <= 2048
                            or any(p.header.frame_id not in ('', c.FRAME_MAP) for p in path.poses)):
                        self.result = 'Invalid exploration path'
                    else:
                        self.planned = tuple((p.pose.position.x, p.pose.position.y) for p in path.poses)
                        if not all(math.isfinite(v) for point in self.planned for v in point):
                            self.result = 'Invalid exploration path'
                elif status == GoalStatus.STATUS_ABORTED and response.result.error_code in (
                        ComputePathToPose.Result.NO_VALID_PATH, ComputePathToPose.Result.GOAL_OCCUPIED):
                    self.result = 'No path'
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
        if self.explorer:
            s = self.supervisor
            mode = 'manual' if s.mode == 'manual' else 'survey' if s.survey and s.active else ''
            pose = self.map_pose() if mode else None
            if pose and s.nav_sent and s.survey:
                # Flood from a fully clear cell even during a corner crossing.
                # Survey checks the link from there to the live pose each tick.
                pose = s.survey.anchor
            self.explorer.update(mode, pose, now)
        self.supervisor.tick(now)
        self.transport.report(now)

    def close(self):
        self.brake()
        self.cancel()
        if self.explorer:
            self.explorer.close()
        self.transport.close()
