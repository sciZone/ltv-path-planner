# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later
"""Obstacles, areas and the exact distances between them and a driven line."""

import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Obstacle:
    """A mapped object, as an upright cylinder."""
    name: str
    x: float
    y: float
    radius: float
    height: float
    underside: float = 0.0      # m above ground, for something to drive under


@dataclass
class Area:
    name: str
    kind: str                   # "keep_out", "time_limit" or "caution"
    ring: list                  # corners (x, y); closed by itself
    max_time_s: float = 0.0     # time_limit
    max_speed: float = 0.0      # caution, m/s
    needs_go: bool = False      # caution: a person says yes before it goes in


@dataclass
class Beacon:
    """A local radio beacon that gives an accurate position around it."""
    x: float
    y: float
    reach: float
    accuracy: float


@dataclass
class Site:
    boundary: list              # corners of the area to stay inside
    obstacles: list = field(default_factory=list)
    areas: list = field(default_factory=list)
    base: tuple = None          # (x, y, antenna height) of the local radio
    beacons: list = field(default_factory=list)
    gravity: float = 1.62       # m/s2, the Moon

    def solid(self, vehicle):
        """The obstacles this vehicle can neither drive over nor under."""
        over = vehicle.get("limits.max_step_m")
        under = vehicle.get("size.height_m") + vehicle.get("limits.overhead_clearance_m")
        return [o for o in self.obstacles if o.height > over
                and not (o.underside > 0 and o.underside >= under)]

    def boulders(self, vehicle):
        """name: extra room to leave beside it, for the solid objects that are
        tall enough to count as a boulder."""
        extra = max(0.0, vehicle.get("limits.boulder_clearance_m")
                    - vehicle.get("limits.clearance_m"))
        return {o.name: extra for o in self.solid(vehicle)
                if o.height > vehicle.get("limits.boulder_height_m")}

    def beacon_accuracy(self, x, y):
        return min((b.accuracy for b in self.beacons
                    if math.hypot(x - b.x, y - b.y) <= b.reach), default=math.inf)

    def keep_outs(self):
        return [a for a in self.areas if a.kind == "keep_out"]


def direction(bearing):
    """Unit vector of a map bearing in degrees."""
    a = math.radians(bearing)
    return math.sin(a), math.cos(a)


def bearing(p, q):
    return math.degrees(math.atan2(q[0] - p[0], q[1] - p[1])) % 360


def turn_between(a, b):
    """Smallest turn from bearing a to bearing b, degrees, never negative."""
    return abs((b - a + 180) % 360 - 180)


def edges(ring):
    r = np.asarray(ring, float)
    if len(r) > 1 and np.allclose(r[0], r[-1]):
        r = r[:-1]
    return r, np.roll(r, -1, axis=0)


def inside(x, y, ring):
    """Even-odd test for arrays of points."""
    x, y = np.asarray(x, float), np.asarray(y, float)
    result = np.zeros(np.broadcast(x, y).shape, bool)
    for (ax, ay), (bx, by) in zip(*edges(ring)):
        if ay != by:
            result ^= ((ay > y) != (by > y)) & (x < (bx - ax) * (y - ay) / (by - ay) + ax)
    return result


def point_segment(x, y, a, b):
    """Distance from points to the segment a-b."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = dx * dx + dy * dy
    t = np.clip(((x - a[0]) * dx + (y - a[1]) * dy) / n, 0, 1) if n else 0.0
    return np.hypot(x - a[0] - t * dx, y - a[1] - t * dy)


def ring_distance(x, y, ring):
    """Distance from points to the outline of a polygon."""
    best = np.full(np.broadcast(x, y).shape, np.inf)
    for a, b in zip(*edges(ring)):
        best = np.minimum(best, point_segment(x, y, a, b))
    return best


def _crosses(p, q, a, b):
    def side(u, v, w):
        return (v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0])
    return side(p, q, a) * side(p, q, b) < 0 and side(a, b, p) * side(a, b, q) < 0


def segment_ring(p, q, ring):
    """Distance between the segment p-q and the outline of a polygon."""
    a, b = edges(ring)
    if any(_crosses(p, q, u, v) for u, v in zip(a, b)):
        return 0.0
    corners = float(point_segment(a[:, 0], a[:, 1], p, q).min())
    ends = float(ring_distance(np.array([p[0], q[0]]), np.array([p[1], q[1]]), ring).min())
    return min(corners, ends)


def nearest(p, q, solid, keep_outs, boundary, extra):
    """(distance, name) of what is closest to the centre line p-q, counting
    the extra room a boulder needs as part of it. Distances into something
    forbidden are 0 or negative."""
    best = (math.inf, "")
    for o in solid:
        best = min(best, (float(point_segment(o.x, o.y, p, q)) - o.radius - extra.get(o.name, 0.0), o.name))
    for area in keep_outs:
        d = segment_ring(p, q, area.ring)
        if inside(p[0], p[1], area.ring):
            d = -d
        best = min(best, (d, area.name))
    d = segment_ring(p, q, boundary)
    if not (inside(p[0], p[1], boundary) and inside(q[0], q[1], boundary)):
        d = -d
    return min(best, (d, "edge of the drivable area"))
