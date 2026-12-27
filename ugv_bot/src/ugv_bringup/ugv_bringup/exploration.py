"""Choose one G at a time, with bounded straight clearance moves between goals."""
from math import copysign, dist

from .frontiers import SETTINGS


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

    def begin(self, now, *, resume=False):
        """Resume a return to the map origin, or survey again from rest."""
        self.since = now
        self.target = None
        self.move = 0.
        if resume:
            self.tried.clear()
        self.detail = 'Waiting for a fresh map'

    def status(self):
        return dict(radio=self.radio, legs=len(self.visited), detail=self.detail, target=self.target,
                    coverage=self.coverage)

    def select(self, io, now):
        """Set a target, wait for fresh inputs, or report a reason to pause."""
        latest = io.explorer.latest
        pose = io.map_pose(since=self.since)
        if (not latest or not io.explorer.current or not self.since <= latest[0] <= now
                or now-latest[0] >= SETTINGS.map_timeout_s or not pose):
            if now-self.since >= SETTINGS.map_timeout_s:
                return 'Waiting for a fresh exploration map and pose'
            return
        if io.nav_busy or not io.still(now):
            return
        view = latest[1]
        if view.message == 'Low clearance' and self.coverage is None:
            return self.select_exit(io, now, view, pose)
        if view.message:
            return view.message
        self.tried.clear()
        if self.coverage is None:
            # A successful visit which uncovered more floor can open a new
            # approach. Mere map refreshes must never reset failed attempts.
            if self.arrival_area is not None and view.area-self.arrival_area >= SETTINGS.min_gain_m2:
                self.failed.clear()
            self.arrival_area = None
            excluded = self.visited + self.failed
            for goal in view.goals:
                if any(dist(goal, old) < SETTINGS.frontier_min_distance for old in excluded):
                    continue
                self.target = goal
                self.start_area = view.area
                self.detail = 'Trying another viewpoint' if self.failed else 'Navigating to frontier'
                return
            # A remaining boundary without a usable viewpoint is not proof
            # of complete coverage. Both outcomes use exactly G 0 0.
            self.coverage = 'incomplete' if view.edges else 'complete'
        self.target = (0., 0.)
        self.detail = f'Returning to origin · Coverage {self.coverage}'

    def select_exit(self, io, now, view, pose):
        """Choose once per direction until a normal survey or explicit resume."""
        if view.moves:
            front, rear = io.gate.straight_room(now)
            for distance in view.moves:
                forward = distance > 0
                if forward in self.tried or abs(distance) >= (front if forward else rear):
                    continue
                # The map worker's pose can differ from the current transform.
                target = view.straight_exit(pose, distance)
                if not target:
                    continue
                self.tried.add(forward)
                self.move, self.target = distance, target
                direction = 'forward' if forward else 'back'
                self.detail = f'Low clearance · Moving {direction} {abs(distance):.2f} m'
                return
        return 'Low clearance · No safe straight move available'

    def check_exit(self, io, now, origin):
        """Recheck the remaining straight path as SLAM and wheel odometry change."""
        latest = io.explorer.latest
        pose = io.map_pose()
        if not latest or not 0 <= now-latest[0] < SETTINGS.map_timeout_s or not pose:
            return 'Clearance move lost map or pose'
        travelled = dist(origin[:2], io.pose[:2])
        left = max(0., abs(self.move)-travelled)
        end = latest[1].straight_exit(pose, copysign(left, self.move))
        if not end or dist(end, self.target) > SETTINGS.path_deviation:
            return 'Clearance move lost its clear path'
        return ''

    def finish(self, result):
        """Decide what follows this G after cancellation and standstill."""
        if self.move:
            if result == 'success':
                return 'next', 'Clearance move finished'
            if result in ('Nav2 collision ahead', 'Nav2 rejected the goal'):
                return 'next', f'{result} · Rechecking clearance'
            return 'paused', f'Clearance move failed · {result}'
        if self.coverage:
            if result == 'success':
                return 'completed', f'Coverage {self.coverage} · Returned to origin'
            return 'paused', f'Return to origin failed · {result} · Coverage {self.coverage}'
        if result == 'success':
            self.visited.append(self.target)
            self.arrival_area = self.start_area
            return 'next', 'Viewpoint reached'
        if result in ('Nav2 aborted', 'Nav2 rejected the goal', 'Nav2 timeout'):
            self.failed.append(self.target)
            return 'next', f'{result} · Checking alternative viewpoints'
        return 'paused', result
