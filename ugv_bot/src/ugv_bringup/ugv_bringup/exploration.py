"""Supervised frontier goals and bounded, straight Nav2 recoveries."""
from math import atan2, cos, dist, inf, isfinite, radians, remainder, sin, tau

from .frontiers import SETTINGS
from .rover_config import PROTECTION
from .utils.constants import HARDWARE


def clear_prefix(view, start, path, max_length=inf):
    """Keep consecutive Nav2 points only while each entire segment is clear."""
    length = 0.
    for i, point in enumerate(path):
        length += dist(start, point)
        if not isfinite(length):
            return ()
        if length > max_length or not view.segment_clear(start, point):
            return path[:i]
        start = point
    return path


def along_heading(pose, distance):
    x, y, yaw = pose
    return x + distance*cos(yaw), y + distance*sin(yaw)


def clear_ahead(view, pose):
    distance = SETTINGS.path_deviation + SETTINGS.braking_margin
    return view.line_clear(pose, along_heading(pose, distance))


def initial_turn(pose, leg):
    """Prefer gentler starts when ranking goals. Nav2 handles turns of any size."""
    x, y = next((p for p in leg if dist(pose[:2], p) >= HARDWARE.min_lookahead_dist), leg[-1])
    return abs(remainder(atan2(y-pose[1], x-pose[0]) - pose[2], tau))


def turn_waypoint(view, pose, target):
    """Give pure pursuit a lateral target when a path starts almost straight behind."""
    xy = pose[:2]
    distance = max(SETTINGS.frontier_min_distance, 2*HARDWARE.xy_goal_tolerance)
    if distance > SETTINGS.max_leg:
        return
    # Prefer a stronger steering cue. Try both sides before the narrower turn.
    for angle in (120, 150):
        options = []
        for side in (1, -1):
            heading = pose[2] + side*radians(angle)
            point = along_heading((*xy, heading), distance)
            if (dist(point, target) < dist(xy, target) and view.segment_clear(xy, point)
                    and view.segment_clear(point, target)):
                options.append(point)
        if options:
            return min(options, key=lambda point: dist(point, target))


def plan_matches(pose, path, target, limits):
    return (len(path) >= 2 and dist(path[0], pose[:2]) <= limits.path_deviation
            and dist(path[-1], target) <= limits.path_deviation
            and all(isfinite(x) and isfinite(y) for x, y in path))


def checked_leg(view, pose, path, target, limits=SETTINGS, *, near_previous=None):
    """Select a reachable viewpoint. Nav2 can replan en route to it."""
    if not plan_matches(pose, path, target, limits):
        return ()
    xy = pose[:2]
    pose_clear = view.clear(xy)
    if not pose_clear or not view.clear(path[0]):
        # Either the real pose or Nav2's snapped start can land in a
        # clipped cell. Join the first reachable point from the real pose.
        if pose_clear:
            # Only compensate for cell rounding, never a real obstruction.
            if not view.line_clear(xy, path[0]):
                return ()
        elif not view.linked_cell(xy, limits.path_deviation):
            return ()
        i = next((i for i, pt in enumerate(path) if view.clear(pt)), None)
        if i is None or any(dist(xy, pt) > limits.path_deviation for pt in path[:i+1]):
            return ()
        point = path[i]
        if not view.line_clear(xy, point):
            return ()
        leg = (xy, *clear_prefix(view, point, path[i:], limits.max_leg-dist(xy, point)))
    else:
        leg = clear_prefix(view, xy, path, limits.max_leg)
    minimum = max(limits.frontier_min_distance, 2*HARDWARE.xy_goal_tolerance)
    if len(leg) < 2 or dist(leg[-1], xy) < minimum:
        # A smoothed plan can clip the inside of an otherwise open corner.
        # Try a goal straight ahead, abreast of the viewpoint. Check both
        # sides of the bend, then let Nav2 plan only to the first stop.
        ahead = (target[0]-xy[0])*cos(pose[2]) + (target[1]-xy[1])*sin(pose[2])
        if minimum <= ahead <= limits.max_leg:
            corner = along_heading(pose, ahead)
            if (dist(corner, target) >= minimum and view.segment_clear(xy, corner)
                    and view.segment_clear(corner, target)):
                return xy, corner
        return ()
    # Prefer the longest useful section ending away from earlier stops.
    if near_previous and near_previous(leg[-1]):
        for i in range(len(leg)-2, 0, -1):
            if dist(leg[i], xy) >= minimum and not near_previous(leg[i]):
                leg = leg[:i+1]
                break
    return tuple(leg)


class Survey:
    """One confirmed survey. A pause discards the goal, never the original exit."""
    def __init__(self, start):
        self.home = start[:2]
        self.legs = self.stalled = self.replans = self.ahead_stops = 0
        self.area = None
        self.arrival = ()
        self.visited = []
        self.leg = ()
        self.reverse = self.backup_requested = False
        self.backups = []
        self.forward_start = None
        self.target = None
        self.detail = ''

    def begin(self, now, resume=False):
        if resume:
            self.stalled, self.area, self.arrival = 0, None, ()
            self.replans = self.ahead_stops = 0
            self.backup_requested = False
            self.backups.clear()
            self.forward_start = None
        self.since = now
        self.anchor = None
        self.leg, self.target = (), None
        self.reverse = False
        self.plans = []
        self.detail = 'Checking arrival on a fresh map' if self.arrival else 'Waiting for a fresh map'

    def status(self):
        prefix = f'Replan {self.replans}/{SETTINGS.max_replans} · ' if self.replans else ''
        return dict(legs=self.legs, detail=prefix+self.detail, target=self.leg[-1] if self.leg else None)

    def replan(self, reason, *, ahead=False):
        """Brake and reassess on a fresh map without counting a leg."""
        if ahead and SETTINGS.max_replans >= 2:
            if self.ahead_stops == 1 and (self.replans < SETTINGS.max_replans or self.backups):
                self.ahead_stops = 2
                return 'next', reason + '. Checking recovery'
            # Give each recovery one forward recheck even if ordinary
            # replans ran out. A repeat still needs two stops and progress.
            if 0 < len(self.backups) < SETTINGS.max_backups:
                self.ahead_stops = 1
                return 'next', reason + '. Rechecking after backup'
        if self.replans >= SETTINGS.max_replans:
            return 'paused', reason + ('. Replan limit reached' if self.replans else '')
        self.replans += 1
        self.ahead_stops = self.ahead_stops+1 if ahead else 0
        return 'next', f'{reason}. Replanning {self.replans}/{SETTINGS.max_replans}'

    def tick(self, io, now):
        """Return a stop transition or None. All motion stays under the usual gate."""
        if self.legs >= SETTINGS.max_legs:
            return 'completed', 'Exploration leg limit reached'
        pose = io.map_pose() if self.leg else io.map_pose(since=self.since)
        if not pose:
            if not self.leg and now-self.since < SETTINGS.map_timeout_s:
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
        if view.message or not view.linked_cell(self.home) or not self.connected(view, pose):
            return 'paused', view.message or 'Clear route back to start lost'
        if self.leg:
            return self.follow(io, pose, view, now)
        if now-self.since >= SETTINGS.leg_timeout_s:
            return 'paused', 'Exploration planning timed out'
        if not io.explorer.current or io.nav_busy or not io.still(now):
            return
        if dist(pose[:2], view.pose[:2]) > SETTINGS.path_deviation:
            return 'paused', 'Position changed while planning'
        if self.arrival:
            target, self.arrival = self.arrival, ()
            if not view.clear(target):
                return self.replan('Exploration target no longer clear')
            if dist(pose[:2], target) > HARDWARE.xy_goal_tolerance + view.geometry[2]:
                return 'paused', 'Exploration leg ended short of its target'
            self.replans = self.ahead_stops = 0
            self.backups.clear()
            self.forward_start = None
            self.legs += 1
            self.visited.append(target)
            if self.legs >= SETTINGS.max_legs:
                return 'completed', 'Exploration leg limit reached'
            self.stalled = self.stalled+1 if view.area-self.area < SETTINGS.min_gain_m2 else 0
            self.area = view.area
        if self.target:
            if io.result is None:
                return
            if io.result not in ('success', 'No path'):
                return 'paused', io.result
            self.plans.append((self.target, io.planned if io.result == 'success' else None))
            self.target = None
        if self.area is None:
            self.area = view.area
        if not view.edges:
            return 'completed', 'No reachable frontiers detected'
        if self.stalled >= SETTINGS.no_gain_limit:
            return 'paused', 'Too little new map coverage'
        if not view.goals:
            return 'paused', 'No accessible frontier viewpoint'
        if self.backup_requested:
            return self.start_backup(io, pose, view, now)
        if self.ahead_stops == 2:
            self.ahead_stops = 0
            if not clear_ahead(view, pose):
                return self.start_backup(io, pose, view, now)
            state, reason = self.replan('Mapped clearance ahead restored')
            if state == 'paused':
                return state, reason
        if len(self.plans) < 3:
            for goal in view.goals:
                if any(dist(goal, old) < SETTINGS.frontier_min_distance for old, _ in self.plans):
                    continue
                if not io.plan_to(goal):
                    return 'paused', 'Nav2 planner unavailable'
                self.target = goal
                self.detail = 'Checking a path'
                return
        options = []
        evaluated = invalid = False
        for target, path in self.plans:
            if not any(dist(target, goal) <= SETTINGS.path_deviation for goal in view.goals):
                continue
            evaluated = True
            if path is None:
                continue
            leg = checked_leg(view, pose, path, target, near_previous=self.near_previous)
            if leg:
                familiar = self.near_previous(target) or self.near_previous(leg[-1])
                turn = initial_turn(pose, leg)
                options.append((turn >= radians(SETTINGS.turnaround_deg), familiar, turn, leg))
            elif not plan_matches(pose, path, target, SETTINGS):
                invalid = True
        if not options:
            if invalid:
                return 'paused', 'Invalid exploration path'
            if not evaluated:
                return self.replan('Frontier viewpoints changed')
            return self.start_backup(io, pose, view, now)
        behind, _, _, leg = min(options, key=lambda option: option[:3])
        waypoint = turn_waypoint(view, pose, leg[-1]) if behind else None
        if waypoint:
            leg = (pose[:2], waypoint)
        if not io.navigate(*leg[-1], None):
            return 'paused', 'Nav2 goal unavailable'
        self.leg, self.started = leg, now
        self.detail = 'Turning towards frontier' if waypoint else 'Navigating to frontier'

    def near_previous(self, point):
        return any(dist(point, old) < SETTINGS.frontier_min_distance for old in self.visited)

    def connected(self, view, pose):
        """Keep a checked link to the exit while passing a clipped cell corner."""
        if self.reverse:
            # follow() checks the entire line from the approved backup start.
            return bool(view.linked_cell(self.leg[0]))
        link = view.linked_cell(pose)
        if link:
            self.anchor = (*link[1], pose[2])
            return True
        # The last fully clear position can be closer than a cell centre.
        return (self.leg and self.anchor and view.clear(self.anchor)
                and dist(self.anchor[:2], pose[:2]) <= SETTINGS.path_deviation
                and view.line_clear(self.anchor, pose))

    def start_backup(self, io, pose, view, now):
        """Only from rest. Reversing alone cannot earn another recovery."""
        self.backup_requested = False
        self.ahead_stops = 0
        if len(self.backups) >= SETTINGS.max_backups:
            return 'paused', 'Exploration backup limit reached'
        if self.backups:
            if not self.forward_start:
                return 'paused', 'No forward approach after backup. Check the area.'
            # Compare with the start of the forward attempt AND every
            # previous blockage. Reject a return to the same pose.
            for old in [self.forward_start, *self.backups]:
                if (dist(old[:2], pose[:2]) < SETTINGS.recovery_progress
                        and abs(remainder(pose[2]-old[2], tau)) < radians(SETTINGS.recovery_turn_deg)):
                    return 'paused', 'No progress after backup. Check the area.'
        end = along_heading(pose, -SETTINGS.backup_distance)
        if not view.clear(end) or not view.line_clear(pose, end):
            return 'paused', 'No clear mapped space for a straight backup'
        # Keep the full checked strip for drift and clearance tests while
        # both Nav2 and the SLAM distance guard brake before its end.
        if not io.back_up(SETTINGS.backup_command_distance, SETTINGS.reverse_limit(HARDWARE)):
            return 'paused', 'Nav2 backup unavailable'
        self.leg = (pose[:2], end)
        self.started = now
        self.backups.append(pose)
        self.forward_start = None
        self.reverse = True
        self.detail = f'Backing up straight {len(self.backups)}/{SETTINGS.max_backups}'

    def follow(self, io, pose, view, now):
        if io.result and io.result != 'success':
            return 'paused', io.result + '. Check the area before resuming.'
        start, target = self.leg[0], self.leg[-1]
        if self.reverse:
            # Check both the approved strip and where the current heading
            # would actually take us. SLAM can disagree with Nav2's odometry.
            travelled = dist(start, pose[:2])
            remaining = max(0., SETTINGS.backup_distance - travelled)
            end = along_heading(pose, -remaining)
            if (dist(end, target) > SETTINGS.path_deviation or not view.clear(target)
                    or not view.line_clear(start, target)
                    or not view.line_clear(start, pose)
                    or not view.line_clear(pose, end)):
                return 'paused', 'Straight backup no longer clear or on course'
            if io.result == 'success' or travelled >= SETTINGS.backup_command_distance:
                return 'next', 'Stopping to reassess after backup'
            if now-self.started >= SETTINGS.leg_timeout_s:
                return 'paused', 'Exploration backup timed out'
            return
        if self.backup_requested:
            return 'next', 'Stopping to check space for Nav2 recovery'
        if not view.clear(target):
            return self.replan('Exploration target no longer clear')
        if io.result == 'success':
            self.arrival = target
            return 'next', 'Stopping to check arrival'
        if now-self.started >= PROTECTION.nav2_goal_timeout_s:
            return 'paused', 'Nav2 timeout'
        if dist(start, pose[:2]) > SETTINGS.max_leg + SETTINGS.path_deviation:
            return self.replan('Exploration leg range reached')
        # The path can change every second. Guard the actual direction of
        # travel on every motor tick, independent of the original preview.
        if io.moving_forward:
            if self.backups and not self.forward_start:
                self.forward_start = pose
            if not clear_ahead(view, pose):
                return self.replan('Mapped clearance ahead lost', ahead=True)
