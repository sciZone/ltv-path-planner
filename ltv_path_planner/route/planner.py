# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later
"""From stops on the map to routes the vehicle can drive.

find_routes() gives the primary route and up to two alternates. Every route is
measured again with exact distances before it is offered: the search works on a
grid, and a grid alone is not proof.
"""

import copy
import math
import re
from dataclasses import dataclass, field, replace

import numpy as np

from .geometry import (bearing, direction, inside, nearest, point_segment, segment_ring,
                       turn_between)
from .search import Grid, search

BACK_OFF = (5.0, 7.0, 9.0, 4.0)     # m, lengths tried for a straight way in
EVERY = 1.0                         # m between checked places on a line
AVOID, AVOID_WITHIN = 6.0, 10.0     # cost and distance that push alternates away
DIFFERENT = 4.0                     # m apart somewhere, to count as another route
LONGEST = 2.5                       # times the primary leg, for an alternate
RESERVE = 4 / 3                     # plan fixes as if the position drifts this much faster: one
                                    # wheel that spins must not stop the vehicle
FIX = ("navigation", "correct_position")
FIX_NAME = "Position fix"           # of a stop that is only for that
NEAREST_FIXES = 3.0                 # m; fixes closer together than this are no plan
FIX_ROUNDS = 5
NEAR_BEND = 5.0                     # m from a bend that added fixes keep, where they can: after
                                    # one it may back up a little and come again, in line
ON_ROUTE = 0.05                     # m
SMALL_TURN = 5.0                    # degrees; less is steering, not a turn


class PlanError(ValueError):
    """Why there is no route, in words for the person planning."""


@dataclass
class Operation:
    item: str
    action: str
    values: dict = field(default_factory=dict)
    planned_s: float = 0.0
    needs_go: bool = False
    if_fails: str = "hold"
    added: bool = False             # by add_fixes(), not by a person


@dataclass
class Stop:
    """A place to stop at, and the work there and on the way to the next stop."""
    name: str
    x: float
    y: float
    arrive: str = "auto"            # "auto", "forward" or "back_in"
    heading: float = None           # way the nose points when stopped; None: any
    safe: bool = False              # a place to retreat to and wait
    operations: list = field(default_factory=list)
    on_the_way: list = field(default_factory=list)      # operations, to the next stop
    detour: float = 0.0             # m the vehicle may leave the lane, to the next stop


@dataclass
class Options:
    clearance: float = None         # None: as in the vehicle file
    start_battery_pct: float = 100.0
    alternates: int = 2
    stay_in_contact: bool = False   # no route out of reach of the local radio


@dataclass
class Point:
    """A corner or a stop. The leg values are for the way TO this point."""
    x: float
    y: float
    stop: int = None                # index of the stop, if it is one
    leg: int = 0                    # which stop to stop part it belongs to
    halt: bool = False              # stops here, though it is not one of the stops
    fix: bool = False               # corrects the position here, though it is not one of the stops
    drive: str = "forward"
    heading: float = None           # nose, on arrival
    speed: float = 0.0
    corridor: float = 0.0           # m to each side the centre may stray
    position_error: float = 0.0     # m the position may be wrong
    expected_error: float = 0.0     # m it is expected to be wrong
    since: float = 0.0              # m driven since the position was corrected, on arrival
    detour: float = 0.0
    gap: float = math.inf           # m free beside the body
    closest: str = ""
    slope: float = 0.0
    along: float = 0.0              # m driven from the start
    arrival: float = 0.0            # s from the start
    battery: float = 100.0          # percent, on arrival
    # speed, corridor, position_error and detour without the work on the way: an
    # exported alternate does not do it. None: there is no such work.
    without_work: dict = None


@dataclass
class Fix:
    """A place where correcting the position keeps the route within its bounds."""
    words: str
    stop: int                       # at this stop, or on the way from it
    at: tuple = None                # where on the way; None: at the stop itself


@dataclass
class Route:
    name: str
    points: list
    # Stops from which it differs from the primary, up to its next stop
    changed: list = field(default_factory=list)
    short: list = field(default_factory=list)       # of `changed`: its own fixes are not enough
    picked: bool = False            # a person made it the primary
    distance: float = 0.0
    duration: float = 0.0
    battery_end: float = 100.0
    out_of_contact: float = 0.0     # m
    cautions: list = field(default_factory=list)    # caution areas it goes through
    fixes: list = field(default_factory=list)       # Fix: where to correct the position
    warnings: list = field(default_factory=list)
    problems: list = field(default_factory=list)

    def tightest(self):
        return min(self.points[1:], key=lambda p: p.gap)

    def steepest(self):
        return max(p.slope for p in self.points)


def bare(p):
    """A point with only what is decided, before measuring."""
    return Point(p.x, p.y, p.stop, p.leg, p.halt, p.fix, p.drive)


def allowed_error(route, p):
    """An alternate does no work on the way where it leaves the primary."""
    return (p.without_work or {} if p.leg in route.changed else {}).get(
        "position_error", p.position_error)


def fix_operation(vehicle):
    action = vehicle.action(*FIX)
    return Operation(*FIX, {}, action.get("planned_s", 0), action.get("needs_go", False), added=True)


class _Planner:
    def __init__(self, vehicle, site, terrain, stops, options, progress, cancelled):
        self.vehicle, self.site, self.terrain = vehicle, site, terrain
        self.stops, self.options = stops, options
        self.progress, self.cancelled = progress, cancelled
        self.clearance = (vehicle.get("limits.clearance_m") if options.clearance is None
                          else options.clearance)
        self.solid, self.keep_outs = site.solid(vehicle), site.keep_outs()
        self.extra = site.boulders(vehicle)
        self.max_tilt = vehicle.max_slope       # of the ground

    # -- exact checks ----------------------------------------------------------
    def nearest(self, p, q):
        return nearest(p, q, self.solid, self.keep_outs, self.site.boundary,
                       self.extra)

    def gap(self, p, q):
        """Room beside the body along p-q, and what is there. A boulder's
        extra room is taken off; free() gives it back, for showing."""
        d, name = self.nearest(p, q)
        return d - self.vehicle.half_width, name

    def free(self, room, name):
        return room + self.extra.get(name, 0.0)

    def need(self, name):
        return self.clearance + self.extra.get(name, 0.0)

    def end_gap(self, p, q):
        """Room around the part of the body that sticks out beyond q, coming
        straight from p."""
        length, w = math.dist(p, q), self.vehicle.half_width
        ux, uy = (q[0] - p[0]) / length, (q[1] - p[1]) / length
        over = max(self.vehicle.get("size.front_m"), self.vehicle.get("size.rear_m"))
        left, right = ((q[0] - s * uy * w, q[1] + s * ux * w) for s in (1, -1))
        far_left, far_right = ((c[0] + ux * over, c[1] + uy * over) for c in (left, right))
        return min(self.nearest(a, b) for a, b in (
            (left, far_left), (far_left, far_right), (far_right, right)))

    def line_ok(self, p, q):
        """Can it drive from p straight to q and stand there?"""
        return (min(self.gap(p, q), self.end_gap(p, q))[0] >= self.clearance
                and float(np.max(self.slopes(p, q))) <= self.max_tilt)

    def turn_room(self, p):
        """Room around the vehicle if it turns in place here."""
        d, name = self.nearest(p, p)
        return d - self.vehicle.turn_radius, name

    def turn_ok(self, p):
        return (self.turn_room(p)[0] >= self.clearance
                and self.slope(p) <= self.max_tilt)

    def slope(self, p):
        value = float(self.terrain.slope(p[0], p[1]))
        return 90.0 if math.isnan(value) else value     # off the elevation map

    def slopes(self, p, q, aside=(0.0,)):
        n = max(2, int(math.dist(p, q) / EVERY) + 1)
        t = np.linspace(0, 1, n)[:, None]
        length = math.dist(p, q) or 1.0
        s = np.asarray(aside)[None, :]
        x = p[0] + t * (q[0] - p[0]) + s * (q[1] - p[1]) / length
        y = p[1] + t * (q[1] - p[1]) - s * (q[0] - p[0]) / length
        return np.nan_to_num(self.terrain.slope(x, y), nan=90.0)

    # -- arriving at a stop and leaving it --------------------------------------
    def ways_in(self, k):
        """(gate, stop) for stop k. With a gate, the vehicle goes there first,
        turns, drives straight in, and leaves the same way."""
        stop = self.stops[k]
        at, where = (stop.x, stop.y), "Stop %d (%s)" % (k + 1, stop.name)
        can_turn = self.turn_ok(at)
        if self.slope(at) > self.max_tilt:
            raise PlanError("%s is on a %.0f° slope. The limit is %.0f°."
                            % (where, self.slope(at), self.max_tilt))
        backwards = stop.arrive == "back_in"
        if can_turn and not backwards:
            return None
        can_reverse = self.vehicle.get("moves.can_reverse")
        room, what = self.turn_room(at)
        if not can_reverse:
            if backwards:
                raise PlanError("%s: this vehicle cannot reverse, so it cannot back in." % where)
            raise PlanError("%s has no room to turn: %.1f m short beside %s, and this vehicle "
                            "cannot reverse out." % (where, self.clearance - room, what))
        if k == 0:
            if can_turn:
                return None
            headings = range(0, 360, 15) if stop.heading is None else (stop.heading,)
        elif stop.heading is None:
            headings = range(0, 360, 15)
        else:
            headings = (stop.heading,)
        # The side it comes from, by a stop of the person's: added fixes change nothing
        before = next((s for s in self.stops[:k][::-1] if not only_fix(s)), self.stops[0]) if k else (
            self.stops[1])
        best = None
        for heading in headings:
            dx, dy = direction(heading)
            sign = 1 if backwards else -1       # the gate is ahead of the nose, or behind it
            for length in BACK_OFF:
                gate = (at[0] + sign * dx * length, at[1] + sign * dy * length)
                if not self.turn_ok(gate) or not self.line_ok(gate, at):
                    continue
                slide = max(0.0, self.slope(gate) - self.vehicle.get("limits.turn_slope_deg"))
                cost = (math.dist(gate, (before.x, before.y)) + length + 5 * slide
                        - 2 * min(self.gap(gate, at)[0], 3.0))
                if best is None or cost < best[0]:
                    best = (cost, gate)
        if best is None:
            facing = "" if stop.heading is None else " facing %.0f°" % stop.heading
            raise PlanError("%s: no safe way in%s. It was tried straight in from %.0f to %.0f m "
                            "away, with %.1f m to spare. Move the stop or change its heading."
                            % (where, facing, min(BACK_OFF), max(BACK_OFF), self.clearance))
        return best[1]

    # -- one leg ------------------------------------------------------------------
    def leg(self, k, extra=None, end=None):
        """Corner points from (the gate of) stop k to (the gate of) the next
        stop, or of the stop `end`."""
        end = k + 1 if end is None else end
        a = self.gates[k] or (self.stops[k].x, self.stops[k].y)
        b = self.gates[end] or (self.stops[end].x, self.stops[end].y)
        straight = self.straight(k)
        if straight:
            gap, name = self.gap(a, b)
            what = "%s from stop %d to stop %d must be straight" % (
                self.words(straight[0]), k + 1, k + 2)
            if gap < self.clearance:
                raise PlanError("%s, but that line comes within %.1f m of %s."
                                % (what, max(self.free(gap, name), 0.0), name))
            if float(np.max(self.slopes(a, b))) > self.max_tilt:
                raise PlanError("%s, but that line is too steep." % what)
            return [a, b] if extra is None else None
        return search(self.grid, a, b, extra, self.cancelled)

    def straight(self, k):
        """The work after stop k that needs one straight line."""
        return [w for w in self.stops[k].on_the_way if (self.action(w) or {}).get("straight")]

    def action(self, work):
        return self.vehicle.action(work.item, work.action)

    def words(self, work):
        action = self.action(work)
        return action["name"] if action else "%s %s" % (work.item, work.action)

    # -- a whole route ------------------------------------------------------------
    def assemble(self, name, legs, changed=()):
        """legs: (from stop, to stop, corners), in order."""
        first = self.stops[0]
        points = [Point(first.x, first.y, stop=0, heading=first.heading)]
        for k, end, corners in legs:
            gate, stop = self.gates[k], self.stops[end]
            if gate:            # out again the way it came in
                out = "forward" if self.stops[k].arrive == "back_in" else "reverse"
                points.append(Point(*gate, leg=k, halt=True, drive=out))
            for corner in corners[1:]:
                points.append(Point(*corner, leg=k))
            if self.gates[end]:
                points[-1].halt = True
                way = "reverse" if stop.arrive == "back_in" else "forward"
                # Turning costs position, and backing in to park needs a good one
                points[-1].fix = stop.arrive == "back_in" and self.can_fix()
                points.append(Point(stop.x, stop.y, leg=k, drive=way))
            points[-1].stop, points[-1].halt = end, False
        route = Route(name, points, list(changed))
        self.measure(route)
        return route

    def measure(self, route):
        v, points = self.vehicle, route.points
        speeds = v.view["speeds"]
        wh = v.get("power.battery_wh")
        turn_w, turn_rate = v.turn_power(self.site.gravity), speeds["turn_deg_s"]
        base = v.get("power.electronics_w")
        battery, time = self.options.start_battery_pct, 0.0
        known_from = 0.0                    # distance at the last position fix
        nose, running = points[0].heading, {}       # running: W of each thing that stays on
        limited = [a for a in self.site.areas if a.kind == "time_limit"]
        in_area = {a.name: 0.0 for a in limited}
        need_position = []
        sliding = []

        def spend(watts, seconds):
            nonlocal battery, time
            battery -= 100 * (watts + base + sum(running.values())) * seconds / 3600 / wh
            time += seconds

        def work_at(point):
            nonlocal known_from
            for op in self.stops[point.stop].operations:
                action = self.action(op)
                if action is None:
                    route.problems.append("%s cannot do \"%s %s\"." % (v.name, op.item, op.action))
                    continue
                supplies = v.supplies(op.item)
                if action.get("stays_on"):
                    running.update(supplies)
                elif op.action == "off":
                    for part in supplies:
                        running.pop(part, None)
                    supplies = {}
                spend(sum(w for part, w in supplies.items() if part not in running), op.planned_s)
                self.count_areas(limited, in_area, [(point.x, point.y)], [op.planned_s])
                if (op.item, op.action) == ("navigation", "correct_position"):
                    known_from = route.distance

        def fix_at(point):
            nonlocal known_from
            fix = fix_operation(v)
            spend(sum(w for part, w in v.supplies(fix.item).items() if part not in running),
                  fix.planned_s)
            self.count_areas(limited, in_area, [(point.x, point.y)], [fix.planned_s])
            known_from = route.distance

        points[0].battery, points[0].slope = battery, self.slope((points[0].x, points[0].y))
        points[0].gap = self.free(*self.turn_room((points[0].x, points[0].y)))
        work_at(points[0])
        for before, p in zip(points, points[1:]):
            a, b = (before.x, before.y), (p.x, p.y)
            length = math.dist(a, b)
            if length < 0.01:
                p.heading, p.arrival, p.battery = nose, round(time), battery
                p.along, p.speed, p.corridor = route.distance, before.speed, before.corridor
                p.position_error, p.expected_error = before.position_error, before.expected_error
                p.without_work, p.since = before.without_work, route.distance - known_from
                if p.stop is not None:
                    work_at(p)
                elif p.fix:
                    fix_at(p)
                continue
            travel = bearing(a, b)
            face = travel if p.drive == "forward" else (travel + 180) % 360
            # turn in place, then drive
            turn = 0.0 if nose is None else turn_between(nose, face)
            if turn >= SMALL_TURN:
                spend(turn_w, turn / turn_rate)
                self.count_areas(limited, in_area, [a], [turn / turn_rate])
                room, what = self.turn_room(a)
                if self.free(room, what) < before.gap:
                    before.gap, before.closest = self.free(room, what), what
                if room < self.clearance - 0.01:
                    route.problems.append("It turns with only %.1f m to %s."
                                          % (self.free(room, what), what))
                steep = self.slope(a)
                if turn > 30 and steep > v.get("limits.turn_slope_deg"):
                    sliding.append((steep, before))
            nose = face
            gap, p.closest = self.gap(a, b)
            p.gap = self.free(gap, p.closest)
            actions = []
            for work in self.stops[p.leg].on_the_way:
                action = self.action(work)
                if action:
                    actions.append((v.items[work.item], action))
                elif before.stop is not None:       # once, not at every corner
                    route.problems.append("%s cannot do \"%s %s\"."
                                          % (v.name, work.item, work.action))
            needs = [a["path_accuracy_m"] for _, a in actions if "path_accuracy_m" in a]
            self.bounds(p, a, b, gap, min(needs, default=None))
            p.speed = speeds["reverse_m_s"] if p.drive == "reverse" else (
                speeds["careful_m_s"] if gap < v.stray or p.slope > self.max_tilt / 2
                else speeds["cruise_m_s"])
            plain = replace(p)
            for _, action in actions:
                p.speed = min(p.speed, action.get("speed_m_s", p.speed))
            # An instrument that does two things at once still has one supply
            supplies = {}
            for item, _ in actions:
                supplies.update(v.supplies(item["id"]))
            if p.drive == "reverse":        # the vehicle does this by itself
                for item in v.items.values():
                    if item.get("on_in_reverse"):
                        supplies.update(v.supplies(item["id"]))
            power = sum(w for part, w in supplies.items() if part not in running)
            # drive it, a metre at a time
            n = max(1, round(length / EVERY))
            t = np.linspace(0, 1, n + 1)
            xs, ys = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
            for area in self.site.areas:
                if area.kind == "caution" and (inside(xs, ys, area.ring).any()
                                               or segment_ring(a, b, area.ring) == 0):
                    p.speed = min(p.speed, area.max_speed)
                    plain.speed = min(plain.speed, area.max_speed)
                    if area.name not in route.cautions:
                        route.cautions.append(area.name)
            if actions:
                self.bounds(plain, a, b, gap, None)
                p.without_work = {k: getattr(plain, k) for k in (
                    "speed", "corridor", "position_error", "detour")}
            z = self.terrain.height(xs, ys)
            climb = np.arctan(np.diff(z) / (length / n))
            seconds = length / n / p.speed
            for c in climb:
                spend(v.drive_power(p.speed, float(c), self.site.gravity) + power, seconds)
            mx, my = (xs[1:] + xs[:-1]) / 2, (ys[1:] + ys[:-1]) / 2
            self.count_areas(limited, in_area, list(zip(mx, my)), [seconds] * n)
            if self.site.base:
                heard = self.terrain.in_contact(mx, my, v.get("radio.antenna_height_m"),
                                                self.site.base, v.get("radio.range_m"))
                route.out_of_contact += float((~heard).sum()) * length / n
            belly = self.terrain.belly_gap(np.column_stack((xs, ys)), [face] * (n + 1), v)
            if belly < 0.1:
                route.problems.append("The ground comes within %.2f m of the underside." % belly)
            route.distance += length
            p.along = route.distance
            drift = (v.get("position.best_error_m")
                     + v.get("position.drift_pct") / 100 * (route.distance - known_from))
            p.expected_error = min(drift, self.site.beacon_accuracy(*b))
            p.since = route.distance - known_from
            if (p.expected_error > allowed_error(route, p) + 1e-6
                    and (not route.changed or p.leg in route.changed)):
                need_position.append(p)
            p.heading, p.arrival, p.battery = face, round(time), battery
            if gap < self.clearance - 0.01:
                route.problems.append("It passes %.1f m from %s." % (max(p.gap, 0), p.closest))
            if p.slope > self.max_tilt:
                route.problems.append("It crosses a %.0f° slope." % p.slope)
            if p.stop is not None:
                wanted = self.stops[p.stop].heading
                if wanted is not None and turn_between(face, wanted) >= SMALL_TURN:
                    turn = turn_between(face, wanted)
                    spend(turn_w, turn / turn_rate)
                    p.gap = min(p.gap, self.free(*self.turn_room(b)))
                    if turn > 30 and self.slope(b) > v.get("limits.turn_slope_deg"):
                        sliding.append((self.slope(b), p))
                    nose = wanted
                if wanted is not None:
                    p.heading = wanted
                work_at(p)
            elif p.fix:
                fix_at(p)
        route.duration, route.battery_end = time, battery
        self.judge(route, limited, in_area, need_position, sliding)

    def bounds(self, p, a, b, gap, need):
        """How far it may stray and how wrong its position may be on this leg:
        the tightest need of an instrument first, else the usual lane, less where it is tight."""
        stray = self.vehicle.stray if need is None else min(need, self.vehicle.stray)
        room = max(gap, 0.02)
        p.corridor = max(0.01, min(stray, 0.55 * room))
        p.position_error = max(0.01, min(2.0 if need is None else need, room - p.corridor))
        p.slope = float(np.max(self.slopes(a, b)))
        allowed = self.stops[p.leg].detour if p.drive == "forward" and need is None else 0.0
        # The whole band it may be in has to be gentle enough, not only the line
        for detour in (allowed, allowed / 2, 0.0):
            wide = p.corridor + p.position_error + detour
            aside = np.linspace(-wide, wide, 2 * math.ceil(wide) + 1)
            if float(np.max(self.slopes(a, b, aside))) <= self.max_tilt:
                p.detour = detour
                break

    @staticmethod
    def count_areas(areas, totals, places, seconds):
        for area in areas:
            xy = np.asarray(places)
            totals[area.name] += float(np.dot(inside(xy[:, 0], xy[:, 1], area.ring), seconds))

    def called(self, k):
        name = self.stops[k].name
        return "stop %d%s" % (k + 1, "" if name == "Stop %d" % (k + 1) else " (%s)" % name)

    def fixes_at(self, k):
        return any((o.item, o.action) == FIX for o in self.stops[k].operations)

    def walk(self, points, known, limit, pick, planned=(), end=(math.inf, math.inf)):
        """(Places for position fixes, the points of the legs where they cannot be
        enough). Goes along the points and puts each fix as late as the leg after
        it allows. known: distance along at the last fix. limit(point): the
        position error allowed on the way to it. pick(first, last): (distance
        along, place) between two distances, or None. planned: where there is a
        fix already. end: (position error, m since the last fix) allowed at the end."""
        v = self.vehicle
        best, drift = v.get("position.best_error_m"), v.get("position.drift_pct") / 100
        places, beyond = [], []
        for a, b in zip(points, points[1:]):
            length, last = b.along - a.along, a.along       # last: the last distance found good
            for d in np.linspace(a.along, b.along, max(1, math.ceil(length)) + 1)[1:] if length else ():
                t = (d - a.along) / length
                heard = self.site.beacon_accuracy(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y))
                error, since = limit(b), math.inf
                if b is points[-1] and d == b.along:
                    error, since = min(error, end[0]), max(end[1], NEAREST_FIXES) + 0.05
                allowed = best + (error - best) / RESERVE
                reach = min((allowed - best) / drift, since)        # m it can go from a fix
                if d - known > since or (d - known > reach and heard > allowed):
                    place = None if reach < NEAREST_FIXES else (
                        pick(max(known + 1, last - reach / 4), last)
                        or pick(max(known + 1, d - reach), last))
                    if place is None:
                        # Too much to ask with some room to spare. Is it without?
                        if (d - known > since
                                or min(best + drift * (b.along - known), heard) > error + 1e-6):
                            beyond.append(b)
                        break
                    known = place[0]
                    places.append(place)
                last = d
            if b.along in planned:
                known = b.along
        return places, beyond

    def can_fix(self):
        return self.vehicle.get("position.drift_pct") > 0 and self.vehicle.action(*FIX) is not None

    def find_fixes(self, route):
        """(Where to correct the position on the primary, the points of the legs
        where that cannot be enough)."""
        points = route.points
        if not self.can_fix():
            return [], [p for p in points if p.expected_error > p.position_error + 1e-6]
        places, beyond = self.walk(
            points, 0.0, lambda p: p.position_error, lambda *span: self.new_fix(points, *span),
            {p.along for p in points if p.fix or (p.stop is not None and self.fixes_at(p.stop))})
        return [fix for _, fix in places], beyond

    def with_own_fixes(self, route, primary):
        """An alternate with the position fixes that it needs where it differs
        from the primary. The LTV can take each such part by itself, so it starts
        with the position as the primary has it there, and ends with one that is
        as good as the primary's."""
        if not self.can_fix():
            return route
        passed = {p.stop: p for p in primary.points if p.stop is not None}
        at = [k for k, p in enumerate(route.points) if p.stop is not None]
        points, short = [replace(bare(route.points[0]), heading=self.stops[0].heading)], []
        for i, j in zip(at, at[1:]):
            part = route.points[i:j + 1]
            start, end = part[0], part[-1]
            places = []
            if start.stop in route.changed:
                since = 0.0 if self.fixes_at(start.stop) else passed[start.stop].since
                after = passed[end.stop]
                places, beyond = self.walk(
                    part, start.along - since, lambda p: allowed_error(route, p),
                    lambda *span: self.fix_place(part, *span), {p.along for p in part if p.fix},
                    end=(after.position_error,
                         math.inf if self.fixes_at(end.stop) else after.since))
                if beyond:
                    short.append(start.stop)
            for p in part[1:]:
                while places and places[0][0] <= p.along + 1e-6:
                    x, y = places.pop(0)[1]
                    points.append(Point(float(x), float(y), leg=p.leg, drive=p.drive, fix=True))
                points.append(bare(p))
        result = Route(route.name, points, route.changed, short=short)
        self.measure(result)
        return result

    def new_fix(self, points, first, last):
        """(distance along, Fix) at the last stop between two distances along
        the route, else at the roomiest place there, or None."""
        stops = [q for q in points if q.stop is not None and first <= q.along <= last]
        if stops:
            return stops[-1].along, Fix("at %s" % self.called(stops[-1].stop), stops[-1].stop)
        found = self.fix_place(points, first, last)
        if found is None:
            return None
        k = max(q.stop for q in points if q.stop is not None and q.along <= found[0])
        after = next(q for q in points if q.stop is not None and q.stop > k)
        return found[0], Fix("about %.0f m before %s" % (
            after.along - found[0], self.called(after.stop)), k, found[1])

    def fix_place(self, points, first, last):
        """(distance along, position) of the roomiest place to stop between two
        distances along the route, or None. Away from bends if it can be: turning
        on a slope makes the vehicle slide."""
        found = None
        bends = [p.along for o, p, q in zip(points, points[1:], points[2:])
                 if p.along > o.along and q.along > p.along and turn_between(
                     bearing((o.x, o.y), (p.x, p.y)), bearing((p.x, p.y), (q.x, q.y))) >= SMALL_TURN]
        for a, b in zip(points, points[1:]):
            low, high = max(first, a.along), min(last, b.along)
            if high < low or b.along == a.along or b.drive == "reverse":
                continue
            for d in np.linspace(low, high, max(1, int(high - low)) + 1):
                t = (d - a.along) / (b.along - a.along)
                at = (a.x + t * (b.x - a.x), a.y + t * (b.y - a.y))
                if self.turn_ok(at):
                    score = min(self.turn_room(at)[0], 3.0) - 0.2 * self.slope(at)
                    if any(abs(d - bend) < NEAR_BEND for bend in bends):
                        score -= 10
                    if found is None or score > found[0]:
                        found = (score, float(d), at)
        return found and found[1:]

    def place(self, route, point):
        """Words for where a point is, by the stop before it."""
        if point.stop is not None:
            return "at %s" % self.called(point.stop)
        k = route.points.index(point)
        after = next(q.stop for q in route.points[k:] if q.stop is not None)
        return "between stop %d and stop %d" % (point.leg + 1, after + 1)

    def judge(self, route, limited, in_area, need_position, sliding):
        v = self.vehicle
        low = v.get("limits.min_battery_pct")
        if route.battery_end < low:
            route.problems.append("The battery ends at %.0f%%. The limit is %.0f%%."
                                  % (max(route.battery_end, 0), low))
        for area in limited:
            if in_area[area.name] > area.max_time_s:
                route.problems.append("It spends %.0f minutes in %s. The limit is %.0f."
                                      % (in_area[area.name] / 60, area.name, area.max_time_s / 60))
        if route.out_of_contact > 0:
            text = "%.0f m of it is out of reach of the local radio." % route.out_of_contact
            (route.problems if self.options.stay_in_contact else route.warnings).append(text)
        for name in route.cautions:
            route.warnings.append("It goes through the caution area %s." % name)
        if need_position:
            worst = max(need_position, key=lambda p: p.expected_error - allowed_error(route, p))
            allowed = allowed_error(route, worst)
            digits = 1 if worst.expected_error - allowed >= 0.1 else 2
            route.warnings.append(
                "The position may be %.*f m off %s, where only %.*f m is allowed." % (
                    digits, worst.expected_error, self.place(route, worst),
                    digits, allowed))
        if route.short:
            route.warnings.append(
                "Its own position fixes are not enough from %s. Add position fixes to the primary "
                "first. If that does not help, it needs more room." % " and from ".join(
                    self.called(k) for k in route.short))
        if not route.changed:
            route.fixes, beyond = self.find_fixes(route)
            if route.fixes and not need_position:
                best = v.get("position.best_error_m")
                worst = max(route.points[1:], key=lambda p: (p.expected_error - best)
                            / max(p.position_error - best, 1e-6))
                route.warnings.append(
                    "The position may be %.2f m off %s, where %.2f m is allowed. That is too little "
                    "reserve: one wheel that spins can stop the LTV there." % (
                        worst.expected_error, self.place(route, worst), worst.position_error))
            grows = "it grows %.1f m every 100 m" % v.get("position.drift_pct")
            if route.fixes:
                few = len(route.fixes) <= 3
                route.warnings[-1] += " %s would help%s" % (
                    "A position fix" if len(route.fixes) == 1
                    else "%d position fixes" % len(route.fixes),
                    ": %s." % "; ".join(f.words for f in route.fixes) if few
                    else ", because %s." % grows)
            if beyond:
                p = min(beyond, key=lambda p: p.position_error)
                route.warnings.append(
                    "Position fixes cannot be enough %s: %.2f m is allowed there. Right after a fix "
                    "the position may be %.2f m off, and %s. It needs more room, work that asks for "
                    "less accuracy, or better position sensing." % (
                        self.place(route, p), p.position_error, v.get("position.best_error_m"),
                        grows))
        if sliding:
            steep, point = max(sliding, key=lambda s: s[0])
            route.warnings.append(
                "It turns in place on a %.0f° slope %s. The simulated LTV slides there."
                % (steep, self.place(route, point)))
        for stop, item in without_its_work(self.stops, v):
            route.warnings.append(NO_WORK % (stop.name, item.lower()))
        for k, stop in enumerate(self.stops):
            for op in stop.operations + stop.on_the_way:
                if v.items.get(op.item, {}).get("planned_only"):
                    text = "The simulator cannot do \"%s\" yet." % self.words(op)
                    if text not in route.warnings:
                        route.warnings.append(text)

    # -- everything ------------------------------------------------------------------
    def run(self):
        if len(self.stops) < 2:
            raise PlanError("Add at least two stops: where it starts and where it goes.")
        if not self.vehicle.get("moves.can_turn_in_place"):
            raise PlanError("This planner needs a vehicle that can turn in place.")
        self.grid = Grid(self.site, self.vehicle, self.terrain, self.clearance)
        if self.options.stay_in_contact and self.site.base:
            self.stay_heard()
        self.progress(10)
        for k, stop in enumerate(self.stops):
            room, what = self.gap((stop.x, stop.y), (stop.x, stop.y))
            if room < self.clearance:
                raise PlanError("Stop %d (%s) is too close to %s: %.1f m of room, and the "
                                "vehicle needs %.1f m." % (k + 1, stop.name, what,
                                                           max(self.free(room, what), 0),
                                                           self.need(what)))
        self.gates = [self.ways_in(k) for k in range(len(self.stops))]
        count = len(self.stops) - 1
        # Alternates run between a person's stops, past those only for a position fix
        ends = [k for k, s in enumerate(self.stops) if k in (0, count) or not only_fix(s)]
        spans = list(zip(ends, ends[1:]))
        todo = count + len(spans) * self.options.alternates
        legs = []
        for a, b in spans:          # a fix added on the route leaves it as it is
            # (not where work needs one straight line: that is asked for leg by leg)
            corners = None if b == a + 1 or self.straight(a) else self.leg(a, end=b)
            legs += (corners and self.split(a, b, corners)) or ()
            for k in range(len(legs), b):
                corners = self.leg(k)
                if corners is not None:
                    legs.append((k, k + 1, corners))
                    self.progress(10 + 85 * len(legs) / todo)
                    continue
                raise PlanError("There is no safe way from stop %d (%s) to stop %d (%s) with "
                                "%.1f m to spare on each side. Look at the keep-out areas and "
                                "the clearance." % (k + 1, self.stops[k].name, k + 2,
                                                    self.stops[k + 1].name, self.clearance))
        routes = [self.assemble("Primary", legs)]
        found = [[[p for _, _, corners in legs[a:b] for p in corners]] for a, b in spans]
        for number in range(1, self.options.alternates + 1):
            mine, changed = [], []
            for k, (a, b) in enumerate(spans):
                other = self.alternate(a, b, found[k])
                if other:
                    found[k].append(other)
                    mine.append((a, b, other))
                    changed.append(a)
                else:
                    mine += legs[a:b]
                self.progress(10 + 85 * (count + (number - 1) * len(spans) + k + 1) / todo)
            if not changed:
                break
            routes.append(self.with_own_fixes(
                self.assemble("Alternate %d" % number, mine, changed), routes[0]))
        self.progress(100)
        return routes

    def split(self, start, end, corners):
        """The way from one stop to another as legs between the stops along it,
        or None if those are not on it."""
        legs, line, k = [], [tuple(corners[0])], start + 1
        for a, b in zip(corners, corners[1:]):
            size, done = math.dist(a, b), 0.0
            while k < end and size:
                at = (self.stops[k].x, self.stops[k].y)
                along = ((at[0] - a[0]) * (b[0] - a[0]) + (at[1] - a[1]) * (b[1] - a[1])) / size
                off = float(point_segment(np.array([at[0]]), np.array([at[1]]), a, b)[0])
                if off > ON_ROUTE or along < done - ON_ROUTE or self.gates[k]:
                    break
                legs.append((k - 1, k, [*line, at]))
                line, k, done = [at], k + 1, along
            if math.dist(line[-1], b) > 0.01 or b is corners[-1]:
                line.append(tuple(b))
        return [*legs, (end - 1, end, line)] if k == end else None

    def alternate(self, start, end, known):
        """Another way between two stops, clearly apart from the known ones, or None."""
        extra = np.zeros((self.grid.ny, self.grid.nx))
        for corners in known:
            extra = np.maximum(extra, self.grid.near_line(corners, AVOID_WITHIN))
        corners = self.leg(start, AVOID * extra, end)
        if corners is None:
            return None

        def apart(line, other):
            p = np.vstack([np.linspace(a, b, max(2, int(math.dist(a, b)) + 1))
                           for a, b in zip(line, line[1:])])
            d = np.min([point_segment(p[:, 0], p[:, 1], a, b)
                        for a, b in zip(other, other[1:]) if tuple(a) != tuple(b)], axis=0)
            return float(d.max())

        def length(line):
            return sum(math.dist(a, b) for a, b in zip(line, line[1:]))

        if any(apart(corners, c) < DIFFERENT for c in known):
            return None
        return corners if length(corners) <= LONGEST * length(known[0]) else None

    def stay_heard(self):
        """Leave out of the search all places the local radio does not reach."""
        g, v = self.grid, self.vehicle
        step = 4                    # every 2 m is fine enough for the terrain map
        gx, gy = np.meshgrid(g.xs[::step], g.ys[::step])
        heard = self.terrain.in_contact(gx.ravel(), gy.ravel(), v.get("radio.antenna_height_m"),
                                        self.site.base, v.get("radio.range_m")).reshape(gx.shape)
        fine = np.kron(heard, np.ones((step, step), bool))[:g.ny, :g.nx]
        g.passable, g.drive, g.turn = g.passable & fine, g.drive & fine, g.turn & fine


def find_routes(vehicle, site, terrain, stops, options=None, progress=lambda percent: None,
                cancelled=lambda: False):
    """[primary, alternates...]. Raises PlanError with the reason if there is no
    route, and search.Cancelled when cancelled() becomes true."""
    return _Planner(vehicle, site, terrain, stops, options or Options(), progress,
                    cancelled).run()


def only_fix(s):
    """True for a stop named for position fixes that does nothing else, whoever added it."""
    return bool(s.name == FIX_NAME and s.arrive == "auto" and s.heading is None and not s.safe
                and s.operations and all((o.item, o.action) == FIX for o in s.operations))


def stops_of(route):
    """The numbers of the stops on it. An alternate leaves out those only for a fix."""
    return [p.stop for p in route.points if p.stop is not None]


def usual_operation(item, action):
    """This work with the settings that the vehicle file gives for it."""
    return Operation(item["id"], action["id"], {v["id"]: v["default"] for v in action.get("values", ())},
                     action.get("planned_s", 0), action.get("needs_go", False))


def without_its_work(stops, vehicle):
    """(stop, item) for each stop that is named after an item of the vehicle, such as
    "Drill site", and does not use it. The vehicle drives on from there at once."""
    names = {i["name"]: i["id"] for i, _ in vehicle.actions("stop")}
    return [(s, name) for s in stops for name, item in names.items()
            if re.search(r"\b%s\b" % re.escape(name), s.name, re.IGNORECASE)
            and all(o.item != item for o in s.operations)]


NO_WORK = ("%s has no work for the %s: the vehicle only stops there and drives on. Add it under "
           "\"Work at this stop\" if you want it.")


def without_fixes(stops):
    """The stops without what add_fixes() put in."""
    kept = [s for k, s in enumerate(stops) if k in (0, len(stops) - 1) or not only_fix(s)]
    return [replace(s, operations=[o for o in s.operations if not o.added]) for s in kept]


def add_fixes(vehicle, site, terrain, stops, options=None, progress=lambda percent: None,
              cancelled=lambda: False):
    """The stops with the position fixes that the primary route needs, and no
    others that this added before. A new stop can move the route a little, so
    it looks again until no more are needed."""
    stops = without_fixes(stops)
    options = replace(options or Options(), alternates=0)
    for n in range(FIX_ROUNDS):
        fixes = find_routes(vehicle, site, terrain, stops, options, cancelled=cancelled)[0].fixes
        progress(100 * (n + 1) / FIX_ROUNDS)
        if not fixes:
            break
        for f in reversed(fixes):           # from the end, so that the numbers stay right
            fix = fix_operation(vehicle)
            before = stops[f.stop]
            if f.at is None:
                before.operations.append(fix)
            else:
                stops.insert(f.stop + 1, Stop(
                    FIX_NAME, float(f.at[0]), float(f.at[1]), operations=[fix],     # exactly on the route
                    on_the_way=copy.deepcopy(before.on_the_way), detour=before.detour))
    return stops


def make_primary(vehicle, site, terrain, stops, options, routes, number):
    """(The same routes with another one as the primary, the stops of the plan
    then). The stops for position fixes that the new primary does not pass go,
    so everything is measured again."""
    kept = stops_of(routes[number])
    new, stops = {k: n for n, k in enumerate(kept)}, [stops[k] for k in kept]
    planner = _Planner(vehicle, site, terrain, stops, options, lambda percent: None, lambda: False)

    def leg(route, k):
        return [(round(p.x, 2), round(p.y, 2)) for p in route.points if p.leg == k]

    result = []
    for n, route in enumerate([routes[number]] + routes[:number] + routes[number + 1:]):
        # An alternate's own fixes are placed again, to suit the new primary. The
        # ones where it turns to back in stay.
        points = [replace(bare(p), stop=new.get(p.stop), leg=new[max(k for k in kept if k <= p.leg)])
                  for p in route.points if p.halt or not p.fix]
        points[0].heading = stops[0].heading
        route = Route("Alternate %d" % n if n else "Primary", points, picked=n == 0)
        if n:
            route.changed = [k for k in stops_of(route)[:-1] if leg(route, k) != leg(result[0], k)]
        planner.measure(route)
        result.append(planner.with_own_fixes(route, result[0]) if route.changed else route)
    return result, stops
