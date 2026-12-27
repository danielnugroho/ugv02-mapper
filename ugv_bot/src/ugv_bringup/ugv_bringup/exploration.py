"""Choose one ordinary G destination at a time, only between navigation goals."""
from math import dist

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

    def begin(self, now):
        """Resume a return to the map origin, or survey again from rest."""
        self.since = now
        self.target = None
        self.detail = 'Waiting for a fresh map'

    def status(self):
        return dict(radio=self.radio, legs=len(self.visited), detail=self.detail, target=self.target,
                    coverage=self.coverage)

    def select(self, io, now):
        """Set a target, wait for fresh inputs, or report a reason to pause."""
        latest = io.explorer.latest
        if (not latest or not io.explorer.current or not self.since <= latest[0] <= now
                or now-latest[0] >= SETTINGS.map_timeout_s or not io.map_pose(since=self.since)):
            if now-self.since >= SETTINGS.map_timeout_s:
                return 'Waiting for a fresh exploration map and pose'
            return
        if io.nav_busy or not io.still(now):
            return
        view = latest[1]
        if view.message:
            return view.message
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

    def finish(self, result):
        """Decide what follows this G after cancellation and standstill."""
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
