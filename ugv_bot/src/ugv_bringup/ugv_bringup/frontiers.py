"""Pure occupancy-grid analysis for the Pi's manual preview and supervised survey."""
from array import array
from collections import deque
from dataclasses import dataclass, replace
from itertools import chain, islice
from math import ceil, cos, floor, hypot, isfinite, sin

from .rover_config import BRIDGE, positive

FREE_LIMIT = 35  # Same three occupancy bands as the map display.
UNKNOWN = 255    # ROS -1 as an unsigned image index.
MAX_DOTS = 4096  # Bound the work sent back to the instrument panel.


@dataclass(frozen=True)
class Settings:
    frontier_min_length: float
    frontier_clearance: float
    frontier_min_distance: float
    travel_clearance: float
    body_margin: float
    max_leg: float
    max_turn_deg: float
    reverse_speed: float
    path_deviation: float
    max_path_deviation: float
    max_replans: int
    map_timeout_s: float
    progress_timeout_s: float
    leg_timeout_s: float
    max_legs: int
    min_gain_m2: float
    no_gain_limit: int

    def __post_init__(self):
        for name, value in vars(self).items():
            if name != 'max_replans':
                positive(name, value)
        if type(self.max_replans) is not int or not 0 <= self.max_replans <= 3:
            raise ValueError('max_replans must be an integer from 0 to 3')
        if (self.travel_clearance < self.frontier_clearance or self.max_turn_deg > 90
                or not self.path_deviation <= self.max_path_deviation < self.travel_clearance
                or self.max_leg < self.frontier_min_distance
                or type(self.max_legs) is not int or type(self.no_gain_limit) is not int):
            raise ValueError('Check exploration clearance, leg, turn and retry limits')

    def for_radius(self, radius):
        """Reserve the footprint, base tracking error and body margin once."""
        required = radius + self.path_deviation + self.body_margin
        return replace(self, travel_clearance=max(self.travel_clearance, required))

    def reverse_limit(self, profile):
        return min(self.reverse_speed, profile.speed_reverse, profile.desired_linear_vel)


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

    def clear(self, point, *, extra_cells=0):
        """Every reachable centre already has the required clearance on all sides."""
        if not self.reachable:
            return False
        w, h, res, ox, oy, yaw = self.geometry
        dx, dy = point[0]-ox, point[1]-oy
        x = floor((cos(yaw)*dx+sin(yaw)*dy)/res)
        y = floor((cos(yaw)*dy-sin(yaw)*dx)/res)
        k = extra_cells
        if not (k <= x < w-k and k <= y < h-k):
            return False
        stride = w+2
        centre = (y+1)*stride+x+1
        if not k:
            return bool(self.reachable[centre])
        return all(0 not in self.reachable[i-k:i+k+1]
                   for i in range(centre-k*stride, centre+k*stride+1, stride))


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


def approaches(known, start, stride, radius):
    """Keep a square of known floor around each step of a coarse grid walk."""
    clear = bytearray(len(known))
    # Largest all-free square ending at the current cell. Mark its centre.
    side = 2*radius+1
    sizes = [0]*stride
    for row in range(stride, len(known)-stride, stride):
        diagonal = 0
        for x in range(stride):
            i = row+x
            above = sizes[x]
            sizes[x] = 1+min(above, diagonal, sizes[x-1]) if known[i] else 0
            diagonal = above
            if sizes[x] >= side:
                clear[i-radius*(stride+1)] = 1

    steps = array('i', [-1])*len(known)
    if clear[start]:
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
    """Return frontier cells and up to three suggested viewpoints in map metres."""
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
    steps = approaches(known, start, stride, radius)
    if steps[start] < 0:
        # An unobserved patch behind the antenna can fill in from another
        # viewpoint. It still cannot be used for driving.
        blocked = any(FREE_LIMIT <= v < UNKNOWN
                      for row in range(max(0, y-radius), min(h, y+radius+1))
                      for v in data[row*w+max(0, x-radius):row*w+min(w, x+radius+1)])
        return Preview(edges, message='Low clearance' if blocked else 'Unmapped nearby')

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
            if len(goals) == 3:
                break
    result = Preview(edges, tuple(goals))
    if automatic:
        return replace(result, geometry=grid[:6], reachable=bytes(int(n >= 0) for n in steps),
                       area=(w*h-data.count(UNKNOWN))*res**2, pose=pose)
    return result
