"""Choose one G at a time and recover between goals."""
from math import copysign, dist
import time

from .backtrack import Trail, gap, intersects
from .frontiers import SETTINGS
from .rover_config import PROTECTION


class Survey:
    def __init__(self, radio='supervised'):
        self.radio = radio
        self.visited = []
        self.failed = []
        self.arrival_area = None
        self.coverage = None
        self.target = None
        self.detail = ''
        self.move = 0.
        self.tried = set()
        self.recheck_stamp = None
        self.recheck_used = False
        self.trail = Trail()
        self.backtrack = None
        self.verify_return = None
        self.return_stamp = None
        self.avoid = []
        self.excluded = []
        self.previous_goal = None
        self.plan_retry = False
        self.tight = False

    @property
    def checked_route(self):
        return bool(self.tight or self.avoid)

    def begin(self, now, *, resume=False):
        """Resume a return to the map origin, or survey again from rest."""
        self.since = now
        self.target = None
        self.tight = False
        self.move = 0.
        self.backtrack = None
        self.recheck_stamp = None
        if resume:
            # Manual motion and interruptions break trajectory continuity.
            # The failed approach stays excluded for this Explore run.
            self.trail = Trail()
            self.previous_goal = self.verify_return = None
            self.plan_retry = False
            self.tried.clear()
            self.recheck_used = False
        self.detail = 'Waiting for a fresh map'

    def status(self):
        return dict(radio=self.radio, legs=len(self.visited), detail=self.detail, target=self.target,
                    coverage=self.coverage)

    def select(self, io, now):
        """Set a target, wait for fresh inputs, or report a reason to pause."""
        latest = io.explorer.latest
        pose = io.map_pose(since=self.since)
        if self.recheck_stamp is not None:
            # A second delivery of the same grid is not another observation.
            # Remain disarmed and never extend the deadline on a new callback.
            if now-self.since >= SETTINGS.map_timeout_s:
                io.record_clearance('timeout', now, pose, previous_stamp_ns=self.recheck_stamp)
                return 'Low clearance · Timed out waiting for a fresh map and pose'
            if io.nav_busy or not io.still(now):
                io.record_clearance('interrupted', now, pose)
                return 'Low clearance · Lost standstill while rechecking'
            if (not io.explorer.current or not latest or latest[0] <= self.since
                    or io.explorer.stamp is None or io.explorer.stamp <= self.recheck_stamp):
                return
        if (not latest or not io.explorer.current or not self.since <= latest[0] <= now
                or now-latest[0] >= SETTINGS.map_timeout_s or not pose):
            if now-self.since >= SETTINGS.map_timeout_s:
                return 'Waiting for a fresh exploration map and pose'
            return
        if io.nav_busy or not io.still(now):
            return
        view = latest[1]
        if self.verify_return is not None:
            if (self.return_stamp is None or io.explorer.stamp is None
                    or io.explorer.stamp <= self.return_stamp):
                if now-self.since >= SETTINGS.map_timeout_s:
                    return 'Backtrack · Timed out verifying the clear position'
                return
            if (view.message or gap(pose, self.verify_return) > SETTINGS.path_deviation
                    or not view.linked_cell(pose)):
                io.record_clearance('backtrack_unconfirmed', now, pose, target=self.verify_return)
                return 'Backtrack ended outside verified clear floor'
            io.record_clearance('backtrack_verified', now, pose, target=self.verify_return)
            self.verify_return = None
            self.previous_goal = None
            self.trail = Trail()
        if self.recheck_stamp is not None:
            self.recheck_stamp = None
            if view.message != 'Low clearance':
                io.record_clearance('reassessed', now, pose, result=view.message or 'clear')
        if view.message == 'Low clearance' and self.coverage is None:
            return self.select_exit(io, now, view, pose)
        if view.message:
            return view.message
        # The worker's map pose may differ from the settled pose. Never
        # promote a tight start to a clear stop or an unchecked G.
        self.tight = bool(view.geometry and not view.linked_cell(pose))
        if self.tight and not view.minimum_clear(pose, pose):
            if self.coverage is None:
                return self.select_exit(io, now, view, pose)
            return 'Low clearance · Return start below minimum'
        if not self.tight:
            self.tried.clear()
            self.recheck_used = False
        if self.coverage is None:
            # A successful visit which uncovered more floor can open a new
            # approach. Mere map refreshes must never reset failed attempts.
            if self.arrival_area is not None and view.area-self.arrival_area >= SETTINGS.min_gain_m2:
                self.failed.clear()
            self.arrival_area = None
            excluded = self.visited + self.failed + self.excluded
            for goal in view.goals:
                if (any(dist(goal, old) < SETTINGS.frontier_min_distance for old in excluded)
                        or intersects(self.avoid, goal, goal)):
                    continue
                self.target = goal
                self.previous_goal = goal
                self.start_area = view.area
                self.detail = ('Checking departure clearance' if self.tight else
                               'Checking an alternate route' if self.avoid else
                               'Trying another viewpoint' if self.failed else 'Navigating to frontier')
                return
            if self.tight:
                # No admissible new goal. Retain the original checked
                # straight move, stationary recheck and retrace sequence.
                return self.select_exit(io, now, view, pose)
            # A remaining boundary without a usable viewpoint is not proof
            # of complete coverage. Both outcomes use exactly G 0 0.
            self.coverage = 'incomplete' if view.edges else 'complete'
        self.target = (0., 0.)
        self.detail = f'Returning to origin · Coverage {self.coverage}'

    def find_exit(self, view, pose, front, rear, checks):
        """Search from the current transform, even if the worker found no moves."""
        if not view.geometry or not view.known or not view.reachable:
            return 'invalid_grid'
        # Only search at standstill. Fail closed on unusually expensive grids
        # instead of consuming a whole motor period in the single ROS executor.
        deadline = time.monotonic() + .25 / PROTECTION.control_rate_hz
        if view.linked_cell(pose):
            return 'start_now_clear'
        for length in view.distances():
            for distance in (length, -length):
                target = None
                forward = distance > 0
                if forward in self.tried:
                    reason = 'already_tried'
                elif length >= (front if forward else rear):
                    reason = 'range'
                else:
                    target, reason = view.check_straight(pose, distance)
                    if target and intersects(self.avoid, pose, target):
                        target, reason = None, 'failed_approach'
                if time.monotonic() >= deadline:
                    checks.append((distance, 'budget'))
                    return 'budget'
                checks.append((distance, reason or 'selected'))
                if target is not None:
                    self.move, self.target = distance, target
                    return 'selected'
        return 'no_exit'

    def select_exit(self, io, now, view, pose):
        """One stationary reassessment and at most one move per direction."""
        front, rear = io.gate.straight_room(now)
        checks = []
        result = self.find_exit(view, pose, front, rear, checks)
        wait = (result in ('no_exit', 'start_now_clear') and len(self.tried) < 2
                and not self.recheck_used and io.explorer.stamp is not None)
        event = 'selected' if self.move else 'waiting' if wait else 'exhausted'
        io.record_clearance(event, now, pose, result=result, checks=checks,
                            front_room_m=front, rear_room_m=rear, move_m=self.move,
                            target=self.target, reassessment=self.recheck_used)
        if self.move:
            self.tried.add(self.move > 0)
            direction = 'forward' if self.move > 0 else 'back'
            self.detail = f'Low clearance · Moving {direction} {abs(self.move):.2f} m'
            return
        if wait:
            self.recheck_used = True
            self.recheck_stamp = io.explorer.stamp
            self.since = now
            self.detail = 'Low clearance · Stopped, rechecking on the next map'
            return
        if result == 'budget':
            return 'Low clearance · Straight path check timed out'
        if result == 'no_exit' and self.trail.samples:
            path = self.trail.reverse(now, view, pose, rear, self.avoid)
            if path:
                self.backtrack = path
                self.target = path.poses[-1][:2]
                self.detail = f'Low clearance · Backtracking {path.length:.2f} m'
                io.record_clearance('backtrack', now, pose, path=path.poses,
                                    length_m=path.length, failed_goal=self.previous_goal)
                return
            io.record_clearance('backtrack_declined', now, pose, rear_room_m=rear,
                                result=self.trail.reason, samples=len(self.trail.samples))
            return 'Low clearance · No safe straight move or backtrack'
        return 'Low clearance · No safe straight move available'

    def check_backtrack(self, io, now):
        latest = io.explorer.latest
        pose = io.map_pose()
        if not pose or not latest or not 0 <= now-latest[0] < SETTINGS.map_timeout_s:
            reason = 'lost map or pose'
        elif now-self.backtrack.started > 2*self.backtrack.length/io.reverse_speed + 2.:
            reason = 'timed out'
        else:
            reason = self.backtrack.check(now, latest[1], pose, io.pose, io.gate.straight_room(now)[1])
        if reason:
            io.record_clearance('backtrack_cancel', now, pose, result=reason, index=self.backtrack.index)
            return 'Backtrack · '+reason
        self.return_stamp = io.explorer.stamp
        return ''

    def check_exit(self, io, now, origin):
        """Recheck the remaining straight path as SLAM and wheel odometry change."""
        latest = io.explorer.latest
        pose = io.map_pose()
        if not latest or not 0 <= now-latest[0] < SETTINGS.map_timeout_s or not pose:
            io.record_clearance('cancel', now, pose, result='map_or_pose', move_m=self.move)
            return 'Clearance move lost map or pose'
        travelled = dist(origin[:2], io.pose[:2])
        left = max(0., abs(self.move)-travelled)
        end, reason = latest[1].check_straight(pose, copysign(left, self.move))
        if not end or dist(end, self.target) > SETTINGS.path_deviation:
            io.record_clearance('cancel', now, pose, result=reason or 'deviation',
                                move_m=self.move, remaining_m=left, target=self.target,
                                projected=end, deviation_m=dist(end, self.target) if end else None)
            return 'Clearance move lost its clear path'
        return ''

    def finish(self, result):
        """Decide what follows this G after cancellation and standstill."""
        if self.backtrack:
            if result != 'success':
                return 'paused', f'Backtrack failed · {result}'
            self.verify_return = self.target
            self.avoid.extend(self.backtrack.forbidden())
            if self.previous_goal is not None:
                self.excluded.append(self.previous_goal)
            return 'next', 'Backtrack finished · Verifying clear position'
        if self.move:
            if result == 'success':
                return 'next', 'Clearance move finished'
            if result in ('Nav2 collision ahead', 'Nav2 rejected the goal'):
                return 'next', f'{result} · Rechecking clearance'
            return 'paused', f'Clearance move failed · {result}'
        if result == 'No alternate plan' and not self.plan_retry:
            # The 1 Hz global costmap can lag newly revealed floor. Stay
            # stopped for one more survey before giving up on planning.
            self.plan_retry = True
            return 'next', 'Waiting for a fresh map to plan again'
        self.plan_retry = False
        if self.coverage:
            if result == 'success':
                return 'completed', f'Coverage {self.coverage} · Returned to origin'
            return 'paused', f'Return to origin failed · {result} · Coverage {self.coverage}'
        if result in ('Excluded approach', 'Insufficient route clearance'):
            self.excluded.append(self.target)
            return 'next', 'Skipping route · '+result
        if result == 'success':
            self.visited.append(self.target)
            self.arrival_area = self.start_area
            return 'next', 'Viewpoint reached'
        if result in ('Nav2 aborted', 'Nav2 rejected the goal', 'Nav2 timeout', 'No alternate plan'):
            self.failed.append(self.target)
            return 'next', f'{result} · Checking alternative viewpoints'
        return 'paused', result
