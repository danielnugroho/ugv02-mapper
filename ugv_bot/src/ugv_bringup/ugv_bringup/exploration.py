"""Supervised, short Nav2 paths. Only the mission supervisor can run a survey."""
from itertools import pairwise
from math import atan2, ceil, dist, inf, isfinite, pi, radians, remainder, tau

from .frontiers import SETTINGS
from .utils.constants import HARDWARE


def within_turn_limit(heading, reference, limit_deg):
    """Use the shortest angle across ±π and allow roundoff at the inclusive limit."""
    return abs(remainder(heading - reference, tau)) <= radians(limit_deg) + 1e-12


def closest_point(xy, path):
    """Project onto the finite segments of the current leg, including its ends."""
    nearest = path[0]
    best = dist(xy, nearest)
    for (x, y), (u, v) in pairwise(path):
        dx, dy = u-x, v-y
        length_sq = dx*dx + dy*dy
        if not length_sq:
            continue
        fraction = ((xy[0]-x)*dx + (xy[1]-y)*dy) / length_sq
        t = max(0., min(1., fraction))
        point = x+t*dx, y+t*dy
        error = dist(xy, point)
        if error < best:
            nearest, best = point, error
    return nearest, best


def tracking_limit(view, xy, nearest, limits=SETTINGS):
    """Allow extra error only for complete rings of clear cells at both positions."""
    resolution = view.geometry[2]
    limit = limits.path_deviation
    cells = 0
    while limit < limits.max_path_deviation:
        cells += 1
        if not (view.clear(xy, extra_cells=cells) and view.clear(nearest, extra_cells=cells)):
            break
        limit += resolution
    return min(limit, limits.max_path_deviation)


def clear_prefix(view, start, path, max_length=inf):
    """Keep consecutive Nav2 points only while each entire segment is clear."""
    budget = 8192
    length = 0.
    for i, point in enumerate(path):
        gap = dist(start, point)
        if not isfinite(gap):
            return ()
        length += gap
        if length > max_length or not view.clear(point):
            return path[:i]
        count = max(1, ceil(gap/(view.geometry[2]*.5)))
        budget -= count
        if budget < 0:
            return ()
        dx, dy = point[0]-start[0], point[1]-start[1]
        if any(not view.clear((start[0]+dx*j/count, start[1]+dy*j/count)) for j in range(1, count)):
            return path[:i]
        start = point
    return path


def route_clear(view, start, path):
    """Once sent, the whole leg must remain clear until standstill."""
    return len(clear_prefix(view, start, path)) == len(path)


def initial_turn(pose, leg, reverse):
    """Compare the first steering demand at the controller's minimum lookahead."""
    x, y = next((p for p in leg if dist(pose[:2], p) >= HARDWARE.min_lookahead_dist), leg[-1])
    heading = pose[2] + pi if reverse else pose[2]
    return abs(remainder(atan2(y-pose[1], x-pose[0]) - heading, tau))


def checked_leg(view, pose, path, target, limits=SETTINGS, *, reverse=False, near_previous=None):
    """Validate the plan, then select one clear leg in a single direction."""
    xy = pose[:2]
    if not path or not all(isfinite(x) and isfinite(y) for x, y in path):
        return ()
    if not (dist(path[0], xy) <= limits.path_deviation and dist(path[-1], target) <= limits.path_deviation):
        return ()
    leg = clear_prefix(view, xy, path, limits.max_leg)
    minimum = max(limits.frontier_min_distance, 2*HARDWARE.xy_goal_tolerance)
    if len(leg) < 2 or dist(leg[-1], xy) < minimum:
        return ()
    # Prefer the longest useful section ending away from earlier stops.
    # If all endpoints are familiar, keep the original as a fallback.
    if near_previous and near_previous(leg[-1]):
        for i in range(len(leg)-2, 0, -1):
            if dist(leg[i], xy) >= minimum and not near_previous(leg[i]):
                leg = leg[:i+1]
                break
    # Average out cell stair-steps. Reject large initial turns and switchbacks.
    initial = pose[2] + pi if reverse else pose[2]
    base, previous = pose[:2], initial
    for point in leg:
        gap = dist(base, point)
        if not gap or (gap < limits.path_deviation and point != leg[-1]):
            continue
        heading = atan2(point[1]-base[1], point[0]-base[0])
        if not all(within_turn_limit(heading, ref, limits.max_turn_deg) for ref in (initial, previous)):
            return ()
        base, previous = point, heading
    return tuple(leg)


class Survey:
    """One confirmed survey. A pause discards the path, never the original exit."""
    def __init__(self, start):
        self.home = start[:2]
        self.legs = self.stalled = self.replans = 0
        self.area = None
        self.arrival = ()
        self.visited = []
        self.leg = ()
        self.reverse = False
        self.target = None
        self.detail = ''

    def begin(self, now, resume=False):
        if resume:
            self.stalled, self.area, self.arrival = 0, None, ()
            self.replans = 0
        self.since = now
        self.leg, self.target = (), None
        self.reverse = False
        self.plans = []
        self.detail = 'Checking arrival on a fresh map' if self.arrival else 'Waiting for a fresh map'

    def status(self):
        prefix = f'Replan {self.replans}/{SETTINGS.max_replans} · ' if self.replans else ''
        return dict(legs=self.legs, detail=prefix+self.detail, target=self.leg[-1] if self.leg else None)

    def replan(self, reason):
        """Use the normal brake, cancellation and fresh-map cycle without counting a leg."""
        if self.replans >= SETTINGS.max_replans:
            return 'paused', reason + ('. Replan limit reached' if self.replans else '')
        self.replans += 1
        return 'next', f'{reason}. Replanning {self.replans}/{SETTINGS.max_replans}'

    def tick(self, io, now):
        """Return a stop transition or None. All motion stays under the usual gate."""
        if self.legs >= SETTINGS.max_legs:
            return 'completed', 'Exploration leg limit reached'
        pose = io.map_pose(since=self.since) if self.arrival else io.map_pose()
        if not pose:
            if self.arrival and now-self.since < SETTINGS.map_timeout_s:
                return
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
        leg = self.leg or self.arrival
        if leg:
            if not within_turn_limit(pose[2], self.heading, SETTINGS.max_turn_deg):
                return 'paused', 'Exploration turn limit reached'
            if not route_clear(view, leg[0], leg):
                return 'paused', 'Exploration path no longer clear'
        if self.leg:
            return self.follow(io, pose, view, now)
        if now-self.since >= SETTINGS.leg_timeout_s:
            return 'paused', 'Exploration planning timed out'
        if not io.explorer.current or io.nav_busy or not io.still(now):
            return
        if dist(pose[:2], view.pose[:2]) > SETTINGS.path_deviation:
            return 'paused', 'Position changed while planning'
        if self.arrival:
            # Only a settled SLAM pose can confirm the exact endpoint sent to
            # FollowPath, even when the planned route extended much farther.
            self.arrival = ()
            if dist(pose[:2], leg[-1]) > HARDWARE.xy_goal_tolerance + view.geometry[2]:
                return 'paused', 'Exploration leg ended short of its target'
            deviation = self.check_tracking(pose, view, leg)
            if deviation:
                return deviation
            self.replans = 0
            self.legs += 1
            self.visited.append(leg[-1])
            if self.legs >= SETTINGS.max_legs:
                return 'completed', 'Exploration leg limit reached'
            self.stalled = self.stalled+1 if view.area-self.area < SETTINGS.min_gain_m2 else 0
            self.area = view.area
        if self.target:
            if io.result is None:
                return
            if io.result not in ('success', 'No path'):
                return 'paused', io.result
            self.plans.append((self.target, io.planned if io.result == 'success' else ()))
            self.target = None
        if self.area is None:
            self.area = view.area
        if not view.edges:
            return 'completed', 'No reachable frontiers detected'
        if self.stalled >= SETTINGS.no_gain_limit:
            return 'paused', 'Too little new map coverage'
        if len(self.plans) < 3:
            for goal in view.goals:
                if any(dist(goal, old) < SETTINGS.frontier_min_distance for old, _ in self.plans):
                    continue
                if not io.plan_to(goal):
                    return 'paused', 'Nav2 planner unavailable'
                self.target = goal
                self.detail = 'Checking a path'
                return
        # Prefer new ground in either direction before revisiting a stop.
        # Equal scores keep the original frontier rank.
        options = []
        for reverse in (False, True):
            for target, path in self.plans:
                leg = self.candidate(view, pose, target, path, reverse=reverse)
                if leg:
                    familiar = self.near_previous(target) or self.near_previous(leg[-1])
                    options.append((familiar, reverse, initial_turn(pose, leg, reverse), leg))
        if options:
            _, reverse, _, leg = min(options, key=lambda option: option[:3])
            return self.start_leg(io, pose, leg, now, reverse=reverse)
        reason = 'No clear forward or reverse approach'
        if self.replans:
            return self.replan(reason)
        return 'paused', reason + '. Check the map or reposition.'

    def candidate(self, view, pose, target, path, *, reverse):
        if not any(dist(target, goal) <= SETTINGS.path_deviation for goal in view.goals):
            return ()
        return checked_leg(view, pose, path, target, reverse=reverse, near_previous=self.near_previous)

    def start_leg(self, io, pose, leg, now, *, reverse):
        if not io.follow(leg, reverse=reverse):
            return 'paused', 'Nav2 path controller unavailable'
        self.leg, self.reverse = leg, reverse
        self.detail = 'Reversing on checked path' if reverse else 'Following checked path'
        self.heading = pose[2]
        self.started = self.progress = now
        self.best = dist(pose[:2], leg[-1])

    def near_previous(self, point):
        return any(dist(point, old) < SETTINGS.frontier_min_distance for old in self.visited)

    def permits_motion(self, linear):
        """A nonzero command must match the direction of this checked leg."""
        if not self.leg or not isfinite(linear):
            return False
        return -SETTINGS.reverse_limit(HARDWARE) <= linear < 0. if self.reverse else linear > 0.

    def follow(self, io, pose, view, now):
        if io.result == 'success':
            self.arrival = self.leg
            return 'next', 'Stopping to check arrival'
        # A controller failure or a stalled drive must never trigger a retry.
        if io.result:
            return 'paused', io.result + '. Check the area before resuming.'
        remaining = dist(pose[:2], self.leg[-1])
        if remaining < self.best - view.geometry[2]:
            self.progress, self.best = now, remaining
        if now-self.progress >= SETTINGS.progress_timeout_s or now-self.started >= SETTINGS.leg_timeout_s:
            return 'paused', 'Exploration progress stopped or leg timed out'
        return self.check_tracking(pose, view, self.leg)

    def check_tracking(self, pose, view, leg):
        nearest, error = closest_point(pose[:2], leg)
        if error > SETTINGS.path_deviation:
            limit = tracking_limit(view, pose[:2], nearest)
            if error > limit + 1e-12:
                return self.replan(f'Off course by {error*100:.1f} cm (limit {limit*100:g} cm)')
