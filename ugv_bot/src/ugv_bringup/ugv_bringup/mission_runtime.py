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
from nav2_msgs.action import BackUp, ComputePathToPose, DriveOnHeading, FollowPath, NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.qos import qos_profile_action_status_default
from tf2_ros import Buffer, TransformListener, TransformException

from .backtrack import STOP_RESERVE, gap, intersects
from .clearance_log import ClearanceLog
from .drive_policy import NAV2_SERVERS, SENSORS
from .frontier_observer import FrontierObserver
from .frontiers import MAX_REPOSITION, SETTINGS
from .map_store import SELECTION
from .mission_supervisor import Supervisor
from .mission_transport import MissionSocket
from .rover_config import PROTECTION
from .utils import constants as c
from .utils.math_helpers import euler_to_quaternion, yaw_from_quaternion


class MissionRuntime:
    def __init__(self, node):
        self.node, self.gate = node, node.gate
        self.slam = json.loads(os.environ[SELECTION]) if SELECTION in os.environ else {'mode': 'new'}
        self.pose = self.odom_time = None
        self.handle = self.remaining = self.result = None
        self.sending = self.cancelling = self.cancel_sent = False
        self.accepted_at = 0.
        self.nav_error = ''
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.odom = node.create_subscription(Odometry, c.TOPIC_ODOM_FILTERED, self.on_odom, 1)
        self.action = 'navigate_to_pose'
        self.reverse_speed = min(.10, c.DRIVE_SLOW_SPEED, c.SPEED_REVERSE)
        self.planned = None
        self.bt_plan = None
        self.client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self.behaviors = {}
        self.explorer = None
        if self.slam['mode'] in ('new', 'continue'):
            self.explorer = FrontierObserver(node)
            # Ordinary Explore keeps the Nav2 recovery tree. Its published
            # plans can veto motion, never authorise a velocity or a goal.
            self.plan_sub = node.create_subscription(Path, 'plan', self.observe_plan, 1)
            self.clearance_log = ClearanceLog()
            self.follower = ActionClient(node, FollowPath, 'follow_path')
            self.planner = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
            self.log_drops = 0
            self.behaviors = {name: ActionClient(node, kind, name)
                              for name, kind in (('backup', BackUp), ('drive_on_heading', DriveOnHeading))}
        self.foreign = set()
        self.motion_actions = set()
        self.action_status = [
            node.create_subscription(GoalStatusArray, action+'/_action/status',
                                     self.watch_goals(action), qos_profile_action_status_default)
            for action in ('navigate_to_pose', 'navigate_through_poses', 'follow_path',
                           'backup', 'drive_on_heading', 'spin')]
        self.supervisor = Supervisor(self, 'manual' if self.gate.manual else 'mission')
        self.transport = MissionSocket(self.supervisor)

    def watch_goals(self, action):
        def observe(msg):
            active = {bytes(s.goal_info.goal_id.uuid) for s in msg.status_list
                      if s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                                      GoalStatus.STATUS_CANCELING)}
            if action in ('follow_path', 'backup', 'drive_on_heading', 'spin'):
                # A navigator may report a terminal result while its child
                # action is still cancelling. Wait for both before handover.
                if active:
                    self.motion_actions.add(action)
                else:
                    self.motion_actions.discard(action)
                if (action != 'drive_on_heading'
                        and (not self.supervisor.survey or not self.supervisor.active)):
                    self.foreign.discard(action)
                    return
                # NavigateToPose owns the controller and recovery actions.
                # During a replan, FollowPath can briefly have a pending goal
                # while the previous one is still executing.
                if (self.action == 'navigate_to_pose' and (self.handle or self.sending)
                        and ((action == 'follow_path' and len(active) <= 2)
                             or (action == 'backup' and len(active) <= 1))):
                    self.foreign.discard(action)
                    return
            if action == self.action:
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

    @property
    def nav_busy(self):
        return self.sending or self.handle is not None or bool(self.nav_error or self.motion_actions)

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
        straight = self.action in ('drive_on_heading', 'backup')
        direct = straight or self.action == 'follow_path'
        permitted = (s.mode == 'mission' and not s.switching and not self.nav_error and not self.foreign
                     and s.state == 'running' and s.nav_sent and not self.cancelling
                     and (self.handle is not None or (direct and self.sending)))
        linear, angular = msg.linear.x, msg.angular.z
        if permitted and self.action == 'compute_path_to_pose':
            permitted = False  # A planner never owns velocity.
        if permitted and self.action == 'follow_path':
            reverse = s.survey.backtrack is not None
            permitted = (source == 'drive/nav2' and
                         ((-self.reverse_speed-1e-6 <= linear < 0 or linear == angular == 0.)
                          if reverse else linear >= 0))
        if permitted and straight:
            # A straight behaviour owns no controller, turn or other behaviour.
            permitted = (source == 'drive/behavior' and not angular
                         and (linear <= 0 if self.action == 'backup' else linear >= 0))
        valid = False
        if permitted and source in NAV2_SERVERS and writers == 1:
            endpoints = self.node.get_publishers_info_by_topic(source)
            valid = bool(endpoints) and all(
                e.node_name == NAV2_SERVERS[source] and e.node_namespace == self.node.get_namespace()
                for e in endpoints)
        if not permitted or not valid:
            if linear or angular:
                self.gate.conflict(now)
            return
        # Drop any command that predates acceptance, including an early
        # publication by a direct controller or behaviour. Never apply or queue it.
        if self.handle is None or age < 0 or now-age < self.accepted_at:
            return
        self.gate.ros_command(source, linear, angular, stamp, now, age, writers, managed_nav2=True)

    def navigate(self, x, y, bearing):
        if self.nav_busy or not self.client.server_is_ready():
            return False
        yaw = self.map_yaw() if bearing is None else -math.radians(bearing)
        if yaw is None:
            return False
        target = self.waypoint(x, y, yaw)
        self.bt_plan = None
        if self.supervisor.survey and self.supervisor.survey.checked_route:
            # A tight departure or excluded approach needs approval of the
            # actual path. No unchecked BT replans or backups on this leg.
            if not self.planner.server_is_ready() or not self.follower.server_is_ready():
                return False
            self.planned = None
            goal = ComputePathToPose.Goal(goal=target, planner_id='GridBased', use_start=False)
            return self.send_goal('compute_path_to_pose', self.planner, goal)
        goal = NavigateToPose.Goal(pose=target)
        return self.send_goal('navigate_to_pose', self.client, goal)

    def observe_plan(self, path):
        s = self.supervisor
        if s.survey and s.nav_sent and self.action == 'navigate_to_pose' and path.poses:
            self.bt_plan = path

    def check_navigation(self, now, *, settled=False):
        """Check the measured centre and each ordinary Explore plan against SLAM."""
        latest, pose = self.explorer.latest, self.map_pose()
        if not pose or not latest or not 0 <= now-latest[0] < SETTINGS.map_timeout_s:
            return 'Missing exploration map or pose'
        view = latest[1]
        if not view.minimum_clear(pose, pose):
            self.record_clearance('below_minimum', now, pose, settled=settled)
            return 'Low clearance · Position below minimum'
        if settled or self.bt_plan is None:
            return
        path, self.bt_plan = self.bt_plan, None
        if path.header.frame_id != c.FRAME_MAP or len(path.poses) > 4096:
            return 'Invalid exploration plan'
        deadline = time.monotonic() + .25 / PROTECTION.control_rate_hz
        prev = pose
        for waypoint in path.poses:
            p = waypoint.pose.position.x, waypoint.pose.position.y
            if (not all(map(math.isfinite, p)) or waypoint.header.frame_id not in ('', c.FRAME_MAP)
                    or not view.minimum_clear(prev, p)):
                self.record_clearance('plan_blocked', now, pose, target=self.supervisor.survey.target)
                return 'Low clearance · Plan below minimum'
            if time.monotonic() >= deadline:
                return 'Exploration plan check timed out'
            prev = p

    def retrace(self, poses):
        if self.nav_busy or not self.follower.server_is_ready():
            return False
        path = Path(poses=[self.waypoint(*p) for p in poses])
        path.header = path.poses[0].header
        return self.follow(path, 'Retrace', 'trail_goal')

    def follow(self, path, controller, checker):
        goal = FollowPath.Goal(path=path, controller_id=controller,
                               goal_checker_id=checker, progress_checker_id='progress_checker')
        return self.send_goal('follow_path', self.follower, goal)

    def check_route(self, now):
        survey = self.supervisor.survey
        pose = self.map_pose()
        if not pose:
            return 'Missing route pose'
        latest = self.explorer.latest
        if not latest or not 0 <= now-latest[0] < SETTINGS.map_timeout_s:
            return 'Missing route map'
        view = latest[1]
        if self.action == 'follow_path':
            # A tracked chassis can cut a turn even on an approved plan.
            ahead = pose[0]+STOP_RESERVE*math.cos(pose[2]), pose[1]+STOP_RESERVE*math.sin(pose[2])
            if intersects(survey.avoid, pose, ahead):
                self.record_clearance('route_cancel', now, pose, target=survey.target)
                return 'Too close to excluded approach'
            if not view.minimum_clear(pose, ahead):
                self.record_clearance('route_cancel', now, pose, target=survey.target, result='clearance')
                return 'Low clearance · Lost departure path'
            return
        if self.planned is None:
            return
        if not self.explorer.current:
            return  # stay stopped until the worker finishes the new grid
        path, self.planned = self.planned, None
        if (self.nav_busy or not self.still(now) or not self.follower.server_is_ready()
                or path.header.frame_id != c.FRAME_MAP or not 0 < len(path.poses) <= 4096):
            return 'Invalid alternate route'
        deadline = time.monotonic() + .25 / PROTECTION.control_rate_hz
        prev = pose
        departing = survey.tight
        for i, waypoint in enumerate(path.poses):
            p = waypoint.pose.position.x, waypoint.pose.position.y
            if (not all(map(math.isfinite, p)) or (not i and gap(p, pose) > .15)
                    or waypoint.header.frame_id not in ('', c.FRAME_MAP)):
                return 'Invalid alternate route'
            # Smac can snap the start behind the actual base. Anchor a
            # sub-cell offset at the measured pose and check the replacement
            # segment before passing that same path to the controller.
            if (not i and departing and len(path.poses) > 1 and view.geometry
                    and gap(p, pose) <= min(view.geometry[2], SETTINGS.path_deviation)):
                waypoint.pose = self.waypoint(*pose).pose
                p = pose[:2]
            if intersects(survey.avoid, prev, p):
                self.record_clearance('route_excluded', now, pose, target=survey.target, segment=(prev, p))
                return 'Excluded approach'
            if (not view.minimum_clear(prev, p) or
                    (departing and not view.line_clear(prev, p, start_allowance=SETTINGS.path_deviation))):
                self.record_clearance('route_blocked', now, pose, target=survey.target, segment=(prev, p))
                return 'Insufficient route clearance'
            if departing and view.linked_cell(p):
                departing = False
            if time.monotonic() >= deadline:
                return 'Alternate route check timed out'
            prev = p
        if gap(prev, survey.target) > .15:
            return 'Invalid alternate route'
        if (not view.minimum_clear(prev, survey.target) or
                (not survey.coverage and not view.linked_cell(survey.target))):
            self.record_clearance('route_blocked', now, pose, target=survey.target, result='destination')
            return 'Insufficient route clearance'
        self.record_clearance('route_checked', now, pose, target=survey.target)
        if not survey.coverage:
            survey.detail = 'Following checked departure' if survey.tight else 'Following alternate route'
        self.follow(path, 'Checked', 'goal_checker')

    def reposition(self, distance):
        """Short, signed motion along the current heading, never a turning G."""
        forward = distance > 0
        action = 'drive_on_heading' if forward else 'backup'
        client = self.behaviors.get(action)
        if (not 0 < abs(distance) <= MAX_REPOSITION or self.nav_busy
                or not client or not client.server_is_ready()):
            return False
        goal = DriveOnHeading.Goal() if forward else BackUp.Goal()
        goal.target.x = distance
        goal.speed = min(c.DRIVE_SLOW_SPEED, c.SPEED_FORWARD if forward else c.SPEED_REVERSE)
        goal.time_allowance.sec = math.ceil(2*abs(distance)/goal.speed + c.SETTLE_TIME)
        return self.send_goal(action, client, goal)

    def send_goal(self, action, client, goal):
        self.action = action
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

    def waypoint(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = c.FRAME_MAP
        pose.header.stamp = self.node.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation = euler_to_quaternion(0., 0., yaw)
        return pose

    def feedback(self, msg):
        if self.handle and msg.goal_id == self.handle.goal_id:
            if self.action == 'navigate_to_pose':
                distance = msg.feedback.distance_remaining
            elif self.action == 'follow_path':
                distance = msg.feedback.distance_to_goal
            elif self.action == 'compute_path_to_pose':
                return
            else:
                distance = abs(self.supervisor.survey.move) - msg.feedback.distance_traveled
            self.remaining = max(0., distance) if math.isfinite(distance) else None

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
                self.foreign.add(self.action)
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
            if self.action == 'compute_path_to_pose':
                if status == GoalStatus.STATUS_SUCCEEDED:
                    self.planned = response.result.path
                    self.result = None  # Planning success earns no viewpoint credit.
                elif status == GoalStatus.STATUS_ABORTED:
                    self.result = 'No alternate plan'
            if self.action in ('backup', 'drive_on_heading') and status == GoalStatus.STATUS_ABORTED:
                if response.result.error_code == response.result.COLLISION_AHEAD:
                    self.result = 'Nav2 collision ahead'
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

    def record_clearance(self, event, now, pose, **fields):
        observer, gate = self.explorer, self.gate
        latest = observer.latest
        view = latest[1] if latest else None
        data = observer.source[2].data if view and observer.source else None
        names = ('front', 'rear', 'left_sonar', 'right_sonar', 'laser_front', 'laser_rear',
                 'sonar_front', 'moving', 'chassis', 'power')
        survey = self.supervisor.survey
        self.clearance_log.record(dict(
            time_ns=time.time_ns(), event=event, epoch=self.supervisor.epoch,
            radio=survey.radio, legs=len(survey.visited), pose=pose, odom_pose=self.pose,
            tried=['forward' if f else 'reverse' for f in sorted(survey.tried)],
            worker_pose=view.pose if view else None, worker_moves=view.moves if view else None,
            clearance_m=view.clearance if view else None, grid_stamp_ns=observer.stamp,
            minimum_clearance_m=view.minimum if view else None, tight_start=survey.tight,
            grid_age_s=now-latest[0] if latest else None, current=observer.current,
            inputs={key: gate.get(key, now) for key in names}, stops=vars(gate.stops),
            input_age_s={k: now-gate.inputs[k][0] for k in names if k in gate.inputs},
            dropped=self.clearance_log.dropped, **fields), view, data)

    def update(self, now):
        s = self.supervisor
        epoch = s.epoch
        rechecking = s.survey and s.survey.recheck_stamp is not None
        if self.gate.manual and (self.foreign or self.motion_actions):
            self.gate.conflict(now)
        self.transport.poll(now)
        if self.explorer:
            mode = 'manual' if s.mode == 'manual' else 'survey' if s.survey and s.active else ''
            pose = self.map_pose() if mode else None
            self.explorer.update(mode, pose, now)
            if (mode == 'survey' and not s.survey.backtrack and not s.switching
                    and (s.state == 'running' or (s.state == 'stopping' and s.after == 'next'))):
                latest = self.explorer.latest
                view = latest[1] if latest and 0 <= now-latest[0] < SETTINGS.map_timeout_s else None
                s.survey.trail.record(now, pose, self.pose, view, self.explorer.current)
        s.tick(now)
        if s.epoch != epoch and s.state == 'stopping':
            if s.survey and (s.survey.move or s.survey.backtrack or rechecking):
                self.record_clearance('stop', now, self.map_pose(), move_m=s.survey.move,
                                      after=s.after, result=s.reason,
                                      nav_result=self.result if s.survey.move or s.survey.backtrack else None)
            if s.after == 'paused':
                name = 'Explore' if s.survey else 'Mission'
                self.node.get_logger().info(f'{name} pause requested · {s.reason}')
        if self.explorer and self.clearance_log.dropped != self.log_drops:
            self.log_drops = self.clearance_log.dropped
            self.node.get_logger().warning(f'Clearance diagnostics dropped {self.log_drops} events')
        self.transport.report(now)

    def close(self):
        self.brake()
        self.cancel()
        if self.explorer:
            self.explorer.close()
            self.clearance_log.close()
        self.transport.close()
