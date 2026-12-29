"""Pure occupancy-grid analysis for the Pi's manual preview and Explore."""
from array import array
from collections import deque
from dataclasses import dataclass, replace
from itertools import chain, islice
from math import ceil, cos, floor, hypot, isfinite, isqrt, sin

from .rover_config import BRIDGE, positive

FREE_LIMIT = 35  # Same three occupancy bands as the map display.
UNKNOWN = 255    # ROS -1 as an unsigned image index.
MAX_DOTS = 4096  # Bound the work sent back to the instrument panel.
MAX_REPOSITION = .50  # Same upper bound per request as the Nav2 G backup.


@dataclass(frozen=True)
class Settings:
    frontier_min_length: float
    frontier_clearance: float
    frontier_min_distance: float
    minimum_clearance: float
    travel_clearance: float
    body_margin: float
    path_deviation: float
    map_timeout_s: float
    backtrack_max_m: float
    backtrack_max_age_s: float
    min_gain_m2: float

    def __post_init__(self):
        for name, value in vars(self).items():
            positive(name, value)
        if (self.travel_clearance < max(self.frontier_clearance, self.minimum_clearance)
                or self.path_deviation >= self.travel_clearance):
            raise ValueError('Check exploration clearance')

    def for_radius(self, radius):
        """Use the physical body once. Only clear stops need the extra tracking room."""
        minimum = max(self.minimum_clearance, round(radius + self.body_margin, 12))
        # Avoid turning 0.23 + 0.07 into seven cells on a 5 cm grid.
        preferred = max(self.travel_clearance, round(minimum + self.path_deviation, 12))
        return replace(self, minimum_clearance=minimum, travel_clearance=preferred)


SETTINGS = Settings(**BRIDGE['exploration'])


@dataclass(frozen=True)
class Preview:
    edges: tuple = ()
    goals: tuple = ()
    message: str = ''
    geometry: tuple = ()
    reachable: bytes = b''
    area: float = 0.
    pose: tuple = ()
    known: bytes = b''
    clearance: float = 0.
    minimum: float = SETTINGS.minimum_clearance
    moves: tuple = ()  # Worker estimates for diagnostics, never motion authorisation.

    def grid_point(self, point):
        _, _, res, ox, oy, yaw = self.geometry
        dx, dy = point[0]-ox, point[1]-oy
        return (cos(yaw)*dx+sin(yaw)*dy)/res, (cos(yaw)*dy-sin(yaw)*dx)/res

    def clear(self, point):
        """Every reachable cell already has the required clearance on all sides."""
        return self.segment_clear(point, point)

    def linked_cell(self, point, limit=SETTINGS.path_deviation):
        """Return a reachable grid index and the checked position inside it."""
        if not self.reachable:
            return
        w, h, res, ox, oy, yaw = self.geometry
        u, v = self.grid_point(point)
        x, y = floor(u), floor(v)
        if not (0 <= x < w and 0 <= y < h):
            return
        index = (y+1)*(w+2)+x+1
        if self.reachable[index]:
            return index, point[:2]
        # A clipped cell never joins the flood. Check a short, continuous
        # link to a neighbouring clear centre, starting with the nearest.
        neighbours = []
        for j in range(y-1, y+2):
            for i in range(x-1, x+2):
                k = (j+1)*(w+2)+i+1
                gap = res*hypot(i+.5-u, j+.5-v)
                if self.reachable[k] and gap <= limit:
                    neighbours.append((gap, k, res*(i+.5), res*(j+.5)))
        for _, k, a, b in sorted(neighbours):
            centre = ox+cos(yaw)*a-sin(yaw)*b, oy+sin(yaw)*a+cos(yaw)*b
            if self.line_clear(point, centre):
                return k, centre

    def minimum_clear(self, start, end):
        """Test the actual segment, including both endpoints, at the shared radius."""
        return self.line_clear(start, end, minimum=True)

    def line_clear(self, start, end, *, start_allowance=0., minimum=False):
        """Check a short motion directly against the edges of non-free cells."""
        if not self.known or (not self.reachable and not minimum):
            return False
        if self.segment_clear(start, end):
            return True  # Even the corners of every crossed cell have room.
        w, h, res = self.geometry[:3]
        x, y = self.grid_point(start)
        a, b = self.grid_point(end)
        r = (self.minimum if minimum else self.clearance)/res
        left, right = floor(min(x, a)-r), ceil(max(x, a)+r)
        bottom, top = floor(min(y, b)-r), ceil(max(y, b)+r)
        if left < 0 or bottom < 0 or right > w or top > h:
            return False
        for j in range(bottom, top):
            row = (j+1)*(w+2)+1  # known includes a one-cell closed border.
            index = self.known.find(0, row+left, row+right)
            while index >= 0:
                u, v = x-(index-row), y-j
                required = r
                if start_allowance:
                    # Only an existing encroachment may use the tracking
                    # allowance. Never approach that cell more closely or
                    # spend the footprint and body margin.
                    gap = hypot(max(-u, 0., u-1), max(-v, 0., v-1))
                    required = max(self.minimum/res, r-start_allowance/res, min(gap, r))
                if near_cell(u, v, a-x, b-y, required):
                    return False
                index = self.known.find(0, index+1, row+right)
        return True

    def check_straight(self, pose, distance, allowance=SETTINGS.path_deviation):
        """Apply the same destination and swept-body tests at selection and in motion."""
        end = pose[0]+distance*cos(pose[2]), pose[1]+distance*sin(pose[2])
        if not self.linked_cell(end, allowance):
            return None, 'destination'
        if not self.line_clear(pose, end, start_allowance=allowance):
            return None, 'swept_path'
        return end, ''

    def straight_exit(self, pose, distance, allowance=SETTINGS.path_deviation):
        return self.check_straight(pose, distance, allowance)[0]

    def distances(self):
        """Shortest first, including the exact limit for fractional grid steps."""
        resolution = self.geometry[2]
        for step in range(1, ceil(MAX_REPOSITION/resolution)+1):
            yield min(step*resolution, MAX_REPOSITION)

    def exits(self, pose, allowance):
        """Find the nearest clear floor along each track direction, in grid increments."""
        options = []
        for sign in (1, -1):
            for length in self.distances():
                distance = sign*length
                if self.straight_exit(pose, distance, allowance):
                    options.append(distance)
                    break
        return tuple(sorted(options, key=abs))

    def segment_clear(self, start, end):
        """Walk every cell crossed by a line, even if it clips just a corner."""
        if not self.reachable:
            return False
        w, h = self.geometry[:2]
        u, v = self.grid_point(start)
        a, b = self.grid_point(end)
        x, y, tx, ty = floor(u), floor(v), floor(a), floor(b)
        if not (0 <= x < w and 0 <= tx < w and 0 <= y < h and 0 <= ty < h):
            return False
        sx, sy = (1 if a >= u else -1), (1 if b >= v else -1)
        # Distance to the first vertical and horizontal cell edges.
        dx = x+1-u if sx > 0 else u-x
        dy = y+1-v if sy > 0 else v-y
        while self.reachable[(y+1)*(w+2)+x+1]:
            if x == tx and y == ty:
                return True
            if y == ty or (x != tx and dx*abs(b-v) < dy*abs(a-u)):
                x += sx
                dx += 1
            else:
                y += sy
                dy += 1
        return False


def near_cell(x, y, dx, dy, radius):
    """Does a segment come strictly within radius of the unit square at (0, 0)?"""
    # The minimum is at an endpoint, an edge crossing or the projection
    # of a corner onto the line. Include both ends even for a stationary pose.
    times = [0., 1.]
    if dx:
        times.extend((-x/dx, (1-x)/dx))
    if dy:
        times.extend((-y/dy, (1-y)/dy))
    length2 = dx*dx + dy*dy
    if length2:
        times.extend(((i-x)*dx + (j-y)*dy)/length2 for i in (0, 1) for j in (0, 1))
    for t in times:
        if 0 <= t <= 1:
            u, v = x+t*dx, y+t*dy
            if hypot(max(-u, 0., u-1), max(-v, 0., v-1)) < radius:
                return True
    return False


def clusters(cells, offsets, minimum):
    """Group adjacent edge cells, including staircase-shaped diagonals."""
    while cells:
        group = [cells.pop()]
        for i in group:
            for d in offsets:
                j = i+d
                if j in cells:
                    cells.remove(j)
                    group.append(j)
        if len(group) >= minimum:
            yield group


def clear_cells(known, stride, radius):
    """Keep only floor with radial clearance, including in diagonal corridors."""
    clear = bytearray(len(known))
    height = len(known)//stride
    if min(stride, height) < 2*radius+3:  # Includes the closed border.
        return clear
    # Each byte is 0 or 1. A shift by 8 tests a whole row's neighbours.
    # Work from the narrow outer slices of the disk to the widest centre.
    rows = [int.from_bytes(known[i:i+stride], 'little') for i in range(0, len(known), stride)]
    safe = rows.copy()
    width = 0
    for dy in range(radius, -1, -1):
        # Nearest *edges* of two cells are one cell closer than their centres.
        # Exclude every cell whose edge gap is strictly below the radius.
        gap = max(0, dy-1)
        span = 1 + isqrt(radius*radius - gap*gap - 1)
        while width < span:
            rows = [row & (row << 8) & (row >> 8) for row in rows]
            width += 1
        for y in range(radius, height-radius):
            safe[y] &= rows[y-dy] & rows[y+dy]
    for y in range(radius, height-radius):
        clear[y*stride:(y+1)*stride] = safe[y].to_bytes(stride, 'little')
    return clear


def approaches(clear, start, stride):
    steps = array('i', [-1])*len(clear)
    steps[start] = 0
    queue = deque([start])
    while queue:
        i = queue.popleft()
        for j in (i-1, i+1, i-stride, i+stride):
            if clear[j] and steps[j] < 0:
                steps[j] = steps[i]+1
                queue.append(j)
    return steps


def viewpoints(group, cardinal, known, steps, radius):
    """Walk inwards through known floor until we find connected, clear cells."""
    seen = set(group)
    layer = group
    for _ in range(2*radius):
        layer = {i+d for i in layer for d in cardinal if known[i+d]} - seen
        if not layer:
            break
        seen.update(layer)
        options = [i for i in layer if steps[i] >= 0]
        if options:
            return options
    return []


def detect(grid, pose, settings=SETTINGS, automatic=False):
    """Rank viewpoints on connected floor. Only the manual preview stops at three."""
    w, h, res, ox, oy, yaw, data = grid
    if (len(data) != w*h or res <= 0 or not all(map(isfinite, (*pose, res, ox, oy, yaw)))):
        return Preview(message='Check pose')
    c, s = cos(yaw), sin(yaw)
    dx, dy = pose[0]-ox, pose[1]-oy
    x, y = floor((c*dx+s*dy)/res), floor((c*dy-s*dx)/res)
    if not (0 <= x < w and 0 <= y < h):
        return Preview(message='Outside map')

    # Add a closed border so a row
    # never wraps into the next and the image boundary is not a frontier.
    stride = w+2
    pixels = bytearray([100])*(stride*(h+2))
    for row in range(h):
        i = (row+1)*stride+1
        pixels[i:i+w] = data[row*w:row*w+w]
    start = (y+1)*stride+x+1
    if pixels[start] >= FREE_LIMIT:
        return Preview(message='Check pose')

    def world(index):
        row, col = divmod(index, stride)
        u, v = (col-0.5)*res, (row-0.5)*res
        return ox+c*u-s*v, oy+s*u+c*v

    # Only free space connected to the rover can contribute frontiers.
    cardinal = (1, -1, stride, -stride)
    known = bytearray(len(pixels))
    known[start] = 1
    queue = deque([start])
    boundary = set()
    while queue:
        i = queue.popleft()
        for d in cardinal:
            j = i+d
            if pixels[j] == UNKNOWN:
                boundary.add(i)
            elif pixels[j] < FREE_LIMIT and not known[j]:
                known[j] = 1
                queue.append(j)

    adjacent = cardinal + (stride+1, stride-1, 1-stride, -stride-1)
    groups = list(clusters(boundary, adjacent, ceil(settings.frontier_min_length/res)))
    if not groups and not automatic:
        return Preview()
    skip = max(1, ceil(sum(map(len, groups))/MAX_DOTS))
    edges = tuple(world(i) for i in islice(chain.from_iterable(groups), 0, None, skip))
    margin = settings.travel_clearance if automatic else settings.frontier_clearance
    radius = ceil(margin/res)
    clear = clear_cells(known, stride, radius)
    floor_map = Preview(geometry=grid[:6], reachable=clear, known=known, clearance=margin,
                        minimum=settings.minimum_clearance)
    seed = floor_map.linked_cell(pose, settings.path_deviation)
    travel = clear
    tight = None
    if not seed:
        # An unobserved patch behind the antenna can fill in from another
        # viewpoint. It still cannot be used for driving.
        blocked = any(FREE_LIMIT <= v < UNKNOWN
                      for row in range(max(0, y-radius), min(h, y+radius+1))
                      for v in data[row*w+max(0, x-radius):row*w+min(w, x+radius+1)])
        if not automatic:
            return Preview(edges, message='Low clearance' if blocked else 'Unmapped nearby')
        if not blocked:
            # Keep the mask for the moving centre check. An unseen cell
            # outside the minimum still cannot be a departure or a goal.
            return replace(floor_map, reachable=b'', edges=edges, message='Unmapped nearby', pose=pose)
        tight = replace(floor_map, edges=edges, message='Low clearance', pose=pose,
                        moves=floor_map.exits(pose, settings.path_deviation))
        # A stopped rover can leave a tight spot on a checked plan. Do not
        # reuse the smaller travel mask for goals, recovery or trail samples.
        if not groups or not floor_map.minimum_clear(pose, pose):
            return tight
        travel = clear_cells(known, stride, ceil(settings.minimum_clearance/res))
        departure = replace(floor_map, reachable=travel, clearance=settings.minimum_clearance)
        seed = departure.linked_cell(pose, settings.path_deviation)
        if not seed:
            return tight

    steps = approaches(travel, seed[0], stride)
    if tight:
        # Keep distances through the departure corridor, but rank only
        # viewpoints on the original, fully clear floor.
        for i, step in enumerate(steps):
            if step >= 0 and not clear[i]:
                steps[i] = -1
    forward = cos(pose[2]), sin(pose[2])
    candidates = []
    for group in groups:
        # Prefer a central viewpoint, breaking ties by heading and grid
        # distance. The centroid itself may be behind a wall or in unknown space.
        cx = sum(i % stride for i in group)/len(group)
        cy = sum(i // stride for i in group)/len(group)
        options = []
        for i in viewpoints(group, cardinal, known, steps, radius):
            gx, gy = world(i)
            dx, dy = gx-pose[0], gy-pose[1]
            distance = hypot(dx, dy)
            if distance < settings.frontier_min_distance:
                continue
            ahead = (dx*forward[0]+dy*forward[1])/distance
            score = len(group)*(1 + .5*ahead)/(1 + steps[i]*res)
            options.append((-hypot(i % stride-cx, i // stride-cy), score, gx, gy))
        if options:
            candidates.append(max(options)[1:])
    goals = []
    for _, gx, gy in sorted(candidates, reverse=True):
        if all(hypot(gx-x, gy-y) >= settings.frontier_min_distance for x, y in goals):
            goals.append((gx, gy))
            if not automatic and len(goals) == 3:
                break
    result = Preview(edges, tuple(goals))
    if automatic:
        if tight and not goals:
            return tight
        return replace(result, geometry=grid[:6], reachable=bytes(int(n >= 0) for n in steps),
                       area=(w*h-data.count(UNKNOWN))*res**2, pose=pose, known=bytes(known),
                       clearance=margin, minimum=settings.minimum_clearance,
                       moves=tight.moves if tight else ())
    return result
