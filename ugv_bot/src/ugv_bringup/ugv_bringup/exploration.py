"""Supervised, short Nav2 paths. Only the mission supervisor can run a survey."""
from math import ceil, cos, dist, isfinite, radians, sin

from .frontiers import SETTINGS
from .utils.constants import HARDWARE


def route_clear(view, start, path):
    """Include gaps between planner samples, with bounded work on the bridge timer."""
    budget = 8192
    for point in path:
        gap = dist(start, point)
        if not isfinite(gap) or not view.clear(point):
            return False
        count = max(1, ceil(gap/(view.geometry[2]*.5)))
        budget -= count
        if budget < 0:
            return False
        dx, dy = point[0]-start[0], point[1]-start[1]
        if any(not view.clear((start[0]+dx*i/count, start[1]+dy*i/count)) for i in range(1, count)):
            return False
        start = point
    return True


def checked_leg(view, pose, path, target, limits=SETTINGS):
    """Check the planner's actual route and retain only a short, gentle section."""
    xy = pose[:2]
    if (not path or dist(path[0], xy) > limits.path_deviation or dist(path[-1], target) > limits.path_deviation
            or not route_clear(view, xy, path)):
        return ()
    forward = cos(pose[2]), sin(pose[2])
    length = 0.
    leg = []
    for point in path:
        length += dist(xy, point)
        if length > limits.max_leg:
            break
        leg.append(point)
        xy = point
    if len(leg) < 2 or dist(leg[-1], pose[:2]) < max(limits.frontier_min_distance, 2*HARDWARE.xy_goal_tolerance):
        return ()
    # Average out cell stair-steps. Reject large initial turns and switchbacks.
    base, previous = pose[:2], forward
    for point in leg:
        gap = dist(base, point)
        if not gap or (gap < limits.path_deviation and point != leg[-1]):
            continue
        dx, dy = point[0]-base[0], point[1]-base[1]
        if min(dx*u+dy*v for u,v in (forward, previous)) < gap*cos(radians(limits.max_turn_deg)):
            return ()
        base, previous = point, (dx/gap, dy/gap)
    return tuple(leg)


class Survey:
    """One confirmed survey. A pause discards the path, never the original exit."""
    def __init__(self, start):
        self.home = start[:2]
        self.legs = self.stalled = 0
        self.area = None
        self.check_gain = False
        self.visited = []
        self.leg = ()
        self.target = None
        self.detail = ''

    def begin(self, now, resume=False):
        if resume:
            self.stalled, self.area, self.check_gain = 0, None, False
        self.since = now
        self.leg, self.target = (), None
        self.rejected = []
        self.detail = 'Waiting for a fresh map'

    def status(self):
        return dict(legs=self.legs, detail=self.detail, target=self.leg[-1] if self.leg else None)

    def tick(self, io, now):
        """Return a stop transition or None. All motion stays under the usual gate."""
        if self.legs >= SETTINGS.max_legs:
            return 'completed', 'Exploration leg limit reached'
        pose = io.map_pose()
        if not pose:
            return 'paused', 'Lost map position'
        latest = io.explorer.latest
        if not latest or latest[0] < self.since:
            if self.leg or now-self.since >= SETTINGS.map_timeout_s:
                return 'paused', 'Waiting for a fresh exploration map'
            return
        stamp, view = latest
        if not 0 <= now-stamp < SETTINGS.map_timeout_s:
            return 'paused', 'Exploration map stale'
        if view.message or not view.clear(pose) or not view.clear(self.home):
            return 'paused', view.message or 'Clear route back to start lost'
        if self.leg:
            return self.follow(io, pose, view, now)
        if now-self.since >= SETTINGS.leg_timeout_s:
            return 'paused', 'Exploration planning timed out'
        if not io.explorer.current or io.nav_busy or not io.still(now):
            return
        if dist(pose[:2], view.pose[:2]) > SETTINGS.path_deviation:
            return 'paused', 'Position changed while planning'
        if self.target:
            if io.result is None:
                return
            if io.result not in ('success', 'No path'):
                return 'paused', io.result
            if io.result == 'success' and any(dist(self.target, g) <= SETTINGS.path_deviation for g in view.goals):
                path = checked_leg(view, pose, io.planned, self.target)
                if path and not self.near_previous(path[-1]):
                    if not io.follow(path):
                        return 'paused', 'Nav2 path controller unavailable'
                    self.leg, self.detail = path, 'Following checked path'
                    self.heading = pose[2]
                    self.started = self.progress = now
                    self.best = dist(pose[:2], path[-1])
                    return
            self.rejected.append(self.target)
            self.target = None
        if self.area is None:
            self.area = view.area
        elif self.legs and self.check_gain:
            self.check_gain = False
            self.stalled = self.stalled+1 if view.area-self.area < SETTINGS.min_gain_m2 else 0
            self.area = view.area
        if not view.edges:
            return 'completed', 'No reachable frontiers detected'
        if self.stalled >= SETTINGS.no_gain_limit:
            return 'paused', 'Too little new map coverage'
        if len(self.rejected) < 3:
            for goal in view.goals:
                if self.near_previous(goal) or any(dist(goal, old) < SETTINGS.frontier_min_distance
                                                   for old in self.rejected):
                    continue
                if not io.plan_to(goal):
                    return 'paused', 'Nav2 planner unavailable'
                self.target = goal
                self.detail = 'Checking a path'
                return
        return 'paused', 'No clear forward approach. Check the map or reposition.'

    def near_previous(self, point):
        return any(dist(point, old) < SETTINGS.frontier_min_distance for old in self.visited)

    def follow(self, io, pose, view, now):
        if cos(pose[2]-self.heading) < cos(radians(SETTINGS.max_turn_deg)):
            return 'paused', 'Exploration turn limit reached'
        if (not route_clear(view, self.leg[0], self.leg)
                or min(dist(pose[:2], p) for p in self.leg) > SETTINGS.path_deviation):
            return 'paused', 'Exploration path no longer clear or on course'
        remaining = dist(pose[:2], self.leg[-1])
        if io.result == 'success':
            if remaining > HARDWARE.xy_goal_tolerance + view.geometry[2]:
                return 'paused', 'Exploration leg ended short of its target'
            self.legs += 1
            self.visited.append(self.leg[-1])
            self.check_gain = True
            if self.legs >= SETTINGS.max_legs:
                return 'completed', 'Exploration leg limit reached'
            return 'next', 'Checking the next map'
        if io.result:
            return 'paused', io.result + '. Check the area before resuming.'
        if remaining < self.best - view.geometry[2]:
            self.progress, self.best = now, remaining
        if now-self.progress >= SETTINGS.progress_timeout_s or now-self.started >= SETTINGS.leg_timeout_s:
            return 'paused', 'Exploration progress stopped or leg timed out'
