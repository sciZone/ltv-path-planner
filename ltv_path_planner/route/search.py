# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later
"""The search for a route over the map: a cost grid, A* and straightening.

The vehicle turns in place, so a route is straight lines with turns between
them. Driving straight needs half its width to each side; turning needs its
farthest corner to clear. So a line may pass a gap in which it may not turn.
"""

import heapq
import math

import numpy as np

from .geometry import inside, point_segment, ring_distance

FAR = 12.0          # m; distances are not needed beyond this
SLACK = 0.02        # m kept for rounding
TURN_COST = 3.0     # a turn counts as this many metres of driving
TURN_SLOPE = 2.0    # and this many more for each degree too steep to turn on
NEAR_LIMIT = 5.0    # extra cost of a metre at the steepest slope allowed, from 80% of it up
CAUTION = 2.0       # extra cost of a metre in a caution area
REACH = 80.0        # m, longest single straight line
NEIGHBOURS = ((0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1), (-1, 0), (-1, 1))


class Cancelled(Exception):
    pass


class Grid:
    def __init__(self, site, vehicle, terrain, clearance, res=0.5):
        ring = np.asarray(site.boundary, float)
        self.res = res
        self.x0, self.y0 = ring.min(axis=0)
        nx, ny = np.ceil((ring.max(axis=0) - ring.min(axis=0)) / res).astype(int)
        self.nx, self.ny = int(nx), int(ny)
        self.xs = self.x0 + res * (np.arange(nx) + 0.5)
        self.ys = self.y0 + res * (np.arange(ny) + 0.5)
        gx, gy = np.meshgrid(self.xs, self.ys)

        room = np.where(inside(gx, gy, site.boundary), FAR, -FAR)
        lines = list(zip(site.boundary, list(site.boundary[1:]) + [site.boundary[0]]))
        for a, b in lines:
            near = self._window(min(a[0], b[0]), max(a[0], b[0]), min(a[1], b[1]), max(a[1], b[1]))
            d = point_segment(gx[near], gy[near], a, b)
            room[near] = np.where(room[near] > 0, np.minimum(room[near], d), room[near])
        boulders = site.boulders(vehicle)
        for o in site.solid(vehicle):
            size = o.radius + boulders.get(o.name, 0.0)
            near = self._window(o.x - size, o.x + size, o.y - size, o.y + size)
            d = np.hypot(gx[near] - o.x, gy[near] - o.y) - size
            room[near] = np.minimum(room[near], d)
        for area in site.keep_outs():
            r = np.asarray(area.ring, float)
            near = self._window(r[:, 0].min(), r[:, 0].max(), r[:, 1].min(), r[:, 1].max())
            d = ring_distance(gx[near], gy[near], area.ring)
            d = np.where(inside(gx[near], gy[near], area.ring), -d, d)
            room[near] = np.minimum(room[near], d)

        self.room = room            # m from here to the nearest thing to avoid
        self.slope = terrain.slope(gx, gy)
        self.turn_slope = vehicle.get("limits.turn_slope_deg")
        limit = vehicle.max_slope
        flat = np.nan_to_num(self.slope, nan=90.0) <= limit
        self.passable = flat        # gentle enough; and in reach, if that is asked for
        self.need = vehicle.half_width + clearance + SLACK
        self.drive = flat & (room >= self.need)
        self.turn = flat & (room >= vehicle.turn_radius + clearance + SLACK)
        if not vehicle.get("moves.can_reverse"):
            # It must always have a way out: only where it could turn round
            self.need = vehicle.turn_radius + clearance + SLACK
            self.drive = self.turn
        comfort = vehicle.half_width + max(vehicle.stray + 1.0, 2 * clearance)
        tight = np.clip((comfort - room) / comfort, 0, 1)
        # Each metre counts as more on a slope and close to something
        # and far more where the slope is near the limit
        steep = np.nan_to_num(self.slope, nan=limit) / limit
        self.weight = (1 + 2 * steep ** 2 + NEAR_LIMIT * np.clip(steep * 5 - 4, 0, 1)
                       + 6 * tight ** 2)
        for area in site.areas:
            if area.kind == "caution":
                self.weight += np.where(inside(gx, gy, area.ring), CAUTION, 0.0)

    def _window(self, x0, x1, y0, y1):
        def span(low, high, start, n):
            a = int((low - FAR - start) / self.res)
            b = int((high + FAR - start) / self.res) + 2
            return slice(min(max(a, 0), n), min(max(b, 0), n))
        return span(y0, y1, self.y0, self.ny), span(x0, x1, self.x0, self.nx)

    def cell(self, p):
        return (min(max(int((p[1] - self.y0) / self.res), 0), self.ny - 1),
                min(max(int((p[0] - self.x0) / self.res), 0), self.nx - 1))

    def at(self, cell):
        return float(self.xs[cell[1]]), float(self.ys[cell[0]])

    def room_at(self, x, y):
        """The distance to the nearest thing to avoid, between the cells too."""
        c = np.clip((x - self.x0) / self.res - 0.5, 0, self.nx - 1.001)
        r = np.clip((y - self.y0) / self.res - 0.5, 0, self.ny - 1.001)
        c0, r0 = c.astype(int), r.astype(int)
        fc, fr, room = c - c0, r - r0, self.room
        return ((room[r0, c0] * (1 - fc) + room[r0, c0 + 1] * fc) * (1 - fr)
                + (room[r0 + 1, c0] * (1 - fc) + room[r0 + 1, c0 + 1] * fc) * fr)

    def near_line(self, points, distance):
        """1 on a line, falling to 0 at the given distance from it."""
        result = np.zeros((self.ny, self.nx))
        for a, b in zip(points, points[1:]):
            near = self._window(min(a[0], b[0]), max(a[0], b[0]), min(a[1], b[1]), max(a[1], b[1]))
            gx, gy = np.meshgrid(self.xs[near[1]], self.ys[near[0]])
            d = point_segment(gx, gy, a, b)
            result[near] = np.maximum(result[near], np.clip(1 - d / distance, 0, 1))
        return result


def _astar(grid, allowed, weight, start, goal, cancelled):
    """Cheapest cells from start to goal, turning wherever it likes."""
    nx, ny = grid.nx, grid.ny
    ok = np.zeros((ny + 2, nx + 2), bool)           # a closed frame around the map
    ok[1:-1, 1:-1] = allowed
    w = np.ones((ny + 2, nx + 2))
    w[1:-1, 1:-1] = weight
    row = nx + 2
    s, g = ((c[0] + 1) * row + c[1] + 1 for c in (start, goal))
    ok, w = ok.ravel(), w.ravel().tolist()
    ok[s] = ok[g] = True
    ok = ok.tolist()
    steps = [(dr * row + dc, math.hypot(dr, dc) / 2) for dr, dc in NEIGHBOURS]
    gr, gc = divmod(g, row)
    best, came, done = {s: 0.0}, {}, set()
    queue, count = [(0.0, s)], 0
    while queue:
        _, a = heapq.heappop(queue)
        if a in done:
            continue
        if a == g:
            path = [a]
            while a in came:
                a = came[a]
                path.append(a)
            return [(k // row - 1, k % row - 1) for k in reversed(path)]
        done.add(a)
        count += 1
        if count % 20000 == 0 and cancelled():
            raise Cancelled()
        cost, here = best[a], w[a]
        for step, half in steps:
            b = a + step
            if not ok[b] or b in done:
                continue
            new = cost + half * (here + w[b])
            if new < best.get(b, math.inf):
                best[b], came[b] = new, a
                dr, dc = abs(b // row - gr), abs(b % row - gc)
                heapq.heappush(queue, (new + max(dr, dc) + 0.41421356 * min(dr, dc), b))
    return None


def _astar_turns(grid, weight, start, goal, cancelled):
    """As _astar, but turning only where there is room to. Slower: it searches
    each place once for every direction the vehicle can point there."""
    nx, ny, drive = grid.nx, grid.ny, grid.drive
    turn, cost_of = grid.turn, weight
    turns = TURN_COST / grid.res

    def guess(r, c):
        dr, dc = abs(r - goal[0]), abs(c - goal[1])
        return max(dr, dc) + 0.41421356 * min(dr, dc)

    best = {(start, d): 0.0 for d in range(8)}
    came, done, count = {}, set(), 0
    queue = [(guess(*start), start, d) for d in range(8)]
    heapq.heapify(queue)
    while queue:
        _, a, d = heapq.heappop(queue)
        if (a, d) in done:
            continue
        if a == goal:
            state, path = (a, d), []
            while state is not None:
                if not path or path[-1] != state[0]:
                    path.append(state[0])
                state = came.get(state)
            return path[::-1]
        done.add((a, d))
        count += 1
        if count % 20000 == 0 and cancelled():
            raise Cancelled()
        cost, options = best[(a, d)], []
        b = (a[0] + NEIGHBOURS[d][0], a[1] + NEIGHBOURS[d][1])
        if 0 <= b[0] < ny and 0 <= b[1] < nx and (drive[b] or b == goal):
            step = math.hypot(*NEIGHBOURS[d]) * (cost_of[a] + cost_of[b]) / 2
            options.append(((b, d), cost + step))
        if turn[a]:
            options += [((a, e), cost + turns) for e in range(8) if e != d]
        for state, new in options:
            if new < best.get(state, math.inf):
                best[state], came[state] = new, (a, d)
                heapq.heappush(queue, (new + guess(*state[0]), *state))
    return None


def _straighten(grid, weight, points):
    """The best few straight lines along a path of closely spaced points."""
    p = np.asarray(points, float)
    n = len(p)
    cells = [grid.cell(q) for q in points]
    can_turn = [k in (0, n - 1) or bool(grid.turn[cells[k]]) for k in range(n)]
    turn = TURN_COST + TURN_SLOPE * np.maximum(0, np.array([grid.slope[c] for c in cells])
                                               - grid.turn_slope)
    best, came = [math.inf] * n, [0] * n
    best[0] = 0.0
    for i in range(n - 1):
        if not can_turn[i] or best[i] == math.inf:
            continue
        ends = [j for j in range(i + 1, n) if can_turn[j]
                and math.hypot(*(p[j] - p[i])) <= REACH]
        for j in ends:
            length = math.hypot(*(p[j] - p[i]))
            t = np.linspace(0, 1, max(2, int(length / (grid.res / 2)) + 1))
            x, y = p[i, 0] + t * (p[j, 0] - p[i, 0]), p[i, 1] + t * (p[j, 1] - p[i, 1])
            c = ((x - grid.x0) / grid.res).astype(int)
            r = ((y - grid.y0) / grid.res).astype(int)
            c, r = np.clip(c, 0, grid.nx - 1), np.clip(r, 0, grid.ny - 1)
            # The first and last metre were checked exactly by the caller
            mid = (t * length > 1) & ((1 - t) * length > 1)
            if j > i + 1 and not (grid.passable[r[mid], c[mid]].all()
                                  and (grid.room_at(x[mid], y[mid]) >= grid.need).all()):
                continue
            new = best[i] + length * float(weight[r, c].mean()) + turn[j]
            if new < best[j]:
                best[j], came[j] = new, i
    if best[-1] == math.inf:
        return None
    k, result = n - 1, []
    while True:
        result.append(tuple(points[k]))
        if k == 0:
            return result[::-1]
        k = came[k]


def search(grid, start, goal, extra=None, cancelled=lambda: False):
    """Corner points of a route from start to goal, or None. extra: a cost added
    to each place, to keep away from routes found before."""
    weight = grid.weight if extra is None else grid.weight + extra
    a, b = grid.cell(start), grid.cell(goal)
    if a == b:
        return [tuple(start), tuple(goal)]
    cells = _astar(grid, grid.turn, weight, a, b, cancelled)
    if cells is None:
        cells = _astar_turns(grid, weight, a, b, cancelled)
    if cells is None:
        return None
    # A point every 2 m, and those where the way bends in a narrow place
    points = [tuple(start)]
    for k in range(1, len(cells) - 1):
        before = (cells[k][0] - cells[k - 1][0], cells[k][1] - cells[k - 1][1])
        after = (cells[k + 1][0] - cells[k][0], cells[k + 1][1] - cells[k][1])
        if k % 4 == 0 or before != after:
            points.append(grid.at(cells[k]))
    points.append(tuple(goal))
    return _straighten(grid, weight, points)
