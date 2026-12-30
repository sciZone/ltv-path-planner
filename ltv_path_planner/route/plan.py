# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later
"""The plan as a person edits it, and the file that goes to the vehicle.

save() and load() keep the draft. export() writes plan format 1, DRAFT 2 (see
plan_format/). That format is still under review: everything that
depends on it is in this module.
"""

import hashlib
import json
import math
import re
from dataclasses import asdict, dataclass, field, replace
from datetime import datetime, timezone

import numpy as np

from .geometry import Area, edges, inside
from .planner import (FIX_NAME, NO_WORK, Fix, Operation, Options, PlanError, Point, Route, Stop,
                      fix_operation, usual_operation, without_its_work)

DRAFT = "ltv-planner-draft-1"
MOON = "+proj=stere +lat_0=-90 +lon_0=0 +k=1 +x_0=0 +y_0=0 +R=1737400 +units=m +no_defs"
MAX_WAYPOINTS, MAX_CORNERS, MAX_ALTERNATES, MAX_EVENTS = 200, 63, 4, 8
MAX_SEGMENT_EVENTS = 20
LAST_BIT = 1.0          # m

RESPONSES = {"continue": "Continue", "slow": "Slow down", "detour": "Go around it",
             "hold": "Stop and wait for instructions", "take_alternate": "Take an alternate path",
             "go_to_safe_point": "Go back to the last safe point", "return_home": "Return home"}
FAULTS = {"obstacle": "Obstacle in the way", "off_path": "Outside its lane",
          "position_uncertain": "Position too uncertain", "tilt_high": "Tilt too steep",
          "battery_low": "Battery low", "area_time_over": "Too long in a time-limited area",
          "item_fault": "An instrument or system fails", "link_lost": "Link lost",
          "cannot_decide": "No safe way, or it cannot tell"}
ROUTES = 7              # raise it when routes saved by an older planner should be found again
DETOUR_TRIES = 2        # then the next response
HOLD_ONLY = ("off_path", "position_uncertain", "tilt_high")     # driving on could make it worse
DEFAULT_FAULTS = {
    "obstacle": [["hold", 600], ["take_alternate", 0], ["go_to_safe_point", 0]],
    "off_path": [["hold", 0]], "position_uncertain": [["hold", 0]], "tilt_high": [["hold", 0]],
    "battery_low": [["return_home", 0]], "area_time_over": [["go_to_safe_point", 0]],
    "item_fault": [["hold", 600], ["return_home", 0]], "link_lost": [["continue", 0]],
    "cannot_decide": [["hold", 600], ["go_to_safe_point", 0]]}


def allowed_responses(fault):
    if fault in HOLD_ONLY:
        return ["hold"]
    if fault == "cannot_decide":        # a person decides; it only waits or retreats
        return ["hold", "go_to_safe_point", "return_home"]
    return [r for r in RESPONSES if r != "detour" or fault == "obstacle"]


@dataclass
class Plan:
    name: str = "New plan"
    author: str = ""
    revision: int = 1
    not_before: str = "2026-12-31T12:00:00Z"
    not_after: str = "2026-12-31T18:00:00Z"
    link_lost_after_s: int = 10
    stops: list = field(default_factory=list)
    areas: list = field(default_factory=list)       # drawn by the person
    options: Options = field(default_factory=Options)
    faults: dict = field(default_factory=lambda: json.loads(json.dumps(DEFAULT_FAULTS)))

    def save(self, path, routes=(), found_for=""):
        """found_for: fingerprint() of what the routes were found for."""
        data = {"draft": DRAFT, **asdict(self)}
        if routes:
            data["routes"] = {"found_for": found_for, "routes": [asdict(r) for r in routes]}
        words = json.dumps(data, indent=1, default=_plain)      # first, so a fault leaves the old file
        with open(path, "w", encoding="utf-8") as f:
            f.write(words)

    @classmethod
    def load(cls, path):
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
            if data.pop("draft", None) != DRAFT:
                raise PlanError("This is not a plan saved by the Path Planner.")
            data.pop("routes", None)
            data["stops"] = [_stop(s) for s in data["stops"]]
            data["areas"] = [Area(**a) for a in data["areas"]]
            data["options"] = Options(**data["options"])
            return cls(**data)
        except (OSError, json.JSONDecodeError, KeyError, TypeError, AttributeError) as error:
            raise PlanError("Cannot read this plan: %s" % error) from error


def first_trip(pad, drill, vehicle=None):
    """The stops of a first plan: back in at the drill site, drill, and back in at the pad."""
    there = Stop("Drill site", *drill)
    for item, action in vehicle.actions("stop") if vehicle else ():
        if (item["id"].split(".")[0], action["id"]) == ("drill", "collect_sample"):
            there = replace(there, arrive="back_in", operations=[usual_operation(item, action)])
            break
    return [Stop("Parking pad", *pad, safe=True), there,
            Stop("Parking pad", *pad, arrive="back_in", safe=True)]


def saved_routes(path):
    """(the routes saved with a plan, what they were found for). Routes that
    cannot be read count as none: they can be found again."""
    try:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)["routes"]
        routes = []
        for r in data["routes"]:
            r["points"] = [Point(**p) for p in r["points"]]
            r["fixes"] = [Fix(f["words"], f["stop"], f["at"] and tuple(f["at"])) for f in r["fixes"]]
            routes.append(Route(**r))
        return routes, data["found_for"]
    except (OSError, json.JSONDecodeError, KeyError, TypeError, AttributeError):
        return [], ""


def fingerprint(plan, vehicle, site, terrain):
    """Changes when anything changes that the routes depend on."""
    stops = [{k: v for k, v in asdict(s).items() if k not in ("name", "safe")} for s in plan.stops]
    data = [ROUTES, stops, asdict(plan.options), vehicle.data, asdict(site),
            [terrain.x0, terrain.y0, terrain.res, terrain.z.shape]]
    mark = hashlib.sha256(json.dumps(data, sort_keys=True, default=_plain).encode())
    mark.update(terrain.z.tobytes())
    return mark.hexdigest()


def _plain(value):
    """numpy numbers as ordinary ones, for json."""
    return value.item()


def _stop(data):
    data = dict(data)
    data["operations"] = [Operation(**o) for o in data["operations"]]
    way = data["on_the_way"] or []
    if isinstance(way, dict):       # a plan saved when there could be only one
        way = [way]
    data["on_the_way"] = [Operation(**o) for o in way]
    return Stop(**data)


def slug(text):
    return re.sub(r"[^a-z0-9]+", "-", text.lower()).strip("-")[:32].strip("-") or "plan"


def check_faults(plan, routes):
    """What is wrong with the fault rules, in words."""
    wrong = []
    for fault, title in FAULTS.items():
        steps = plan.faults.get(fault) or []
        if not steps:
            wrong.append("%s: choose a response." % title)
        elif fault == "cannot_decide" and steps[0][0] != "hold":
            wrong.append("%s: it has to stop and wait first." % title)
        for k, (what, wait) in enumerate(steps):
            if what not in allowed_responses(fault):
                wrong.append("%s: \"%s\" is not allowed here." % (title, RESPONSES.get(what, what)))
            if what == "detour" and k:
                wrong.append("%s: going around it can only come first." % title)
            if what == "hold" and k < len(steps) - 1 and wait < 1:
                wrong.append("%s: say how long to wait before the next step." % title)
            if what != "hold" and what != "detour" and k < len(steps) - 1 and what != "take_alternate":
                wrong.append("%s: nothing can come after \"%s\"." % (title, RESPONSES[what]))
        if any(s[0] == "take_alternate" for s in steps) and len(routes) < 2:
            wrong.append("%s: there is no alternate path to take." % title)
        if any(s[0] == "detour" for s in steps) and not any(s.detour for s in plan.stops):
            wrong.append("%s: no segment allows leaving the lane to go around." % title)
    return wrong


def _simple_ring(ring):
    """The ring closed, clockwise or not as it was, with few enough corners.
    A keep-out with too many loses some and grows to still cover all of it."""
    corners = edges(ring)[0]
    if len(corners) > MAX_CORNERS:
        few = corners[::math.ceil(len(corners) / MAX_CORNERS)]
        middle = few.mean(axis=0)
        for grow in np.arange(1.0, 1.2, 0.002):
            bigger = middle + (few - middle) * grow
            if inside(corners[:, 0], corners[:, 1], bigger).all():
                corners = bigger
                break
        else:
            raise PlanError("An area has too many corners (%d). Draw it with at most %d."
                            % (len(corners), MAX_CORNERS))
    points = [[round(float(x), 2), round(float(y), 2)] for x, y in corners]
    return points + [points[0]]


def _circle(x, y, radius, n=16):
    """Corners just outside a circle."""
    r = radius / math.cos(math.pi / n) + 0.01
    return [(x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n))
            for k in range(n)]


def _feature(kind, geometry, coordinates, **properties):
    return {"type": "Feature", "properties": {"kind": kind, **properties},
            "geometry": {"type": geometry, "coordinates": coordinates}}


class _Writer:
    def __init__(self, plan, vehicle):
        self.plan, self.vehicle, self.events = plan, vehicle, 0

    def words(self, operation):
        action = self.vehicle.action(operation.item, operation.action)
        return action["name"] if action else operation.action

    def event_id(self):
        self.events += 1
        return "e%d" % self.events

    def event(self, op):
        action = self.vehicle.action(op.item, op.action)
        planned = int(round(op.planned_s))
        return {"id": self.event_id(), "item": op.item, "action": op.action, "values": op.values,
                "planned_s": planned,
                "timeout_s": int(action.get("timeout_s", math.ceil(planned * 1.3) + 60)),
                "needs_go": op.needs_go, "if_fails": op.if_fails}

    def waypoint(self, p, path, order, identity, start, events=True):
        stop = self.plan.stops[p.stop] if p.stop is not None else None
        work = stop.operations if stop else [fix_operation(self.vehicle)] if p.fix else []
        text = ", ".join(self.words(o) for o in work)
        if stop:
            name = stop.name
        elif p.halt:
            name, text = "Turning place", ", ".join(filter(None, (text, "Stop and turn")))
        else:
            name = FIX_NAME if p.fix else "Corner %d" % order
        properties = dict(
            path=path, id=identity, order=order, name=name[:40], operation=text[:120],
            drive=p.drive, speed_m_s=round(p.speed or self.vehicle.get("speeds.careful_m_s"), 3),
            corridor_m=_down(p.corridor or self.vehicle.stray),
            max_position_error_m=_down(p.position_error or 1.0),
            detour_m=round(p.detour, 2), stop=bool(stop or p.halt or p.fix),
            safe_point=bool(stop and stop.safe),
            planned_arrival_s=max(0, int(p.arrival - start)),
            events=[self.event(o) for o in work] if events else [])
        if stop and stop.heading is not None:
            properties["heading_deg"] = round(stop.heading, 1) % 360
        return _feature("waypoint", "Point", [round(p.x, 2), round(p.y, 2)], **properties)


def _down(value):
    return max(0.01, math.floor(value * 100 + 1e-6) / 100)


def _plain_leg(route, leg):
    """The points of one leg, up to and with its last stop, as they are without
    the work on the way."""
    result, saved = [], 0.0
    for before, p in zip(route.points, route.points[1:]):
        if p.leg != leg:
            continue
        if p.without_work:
            saved += (p.along - before.along) * (1 / p.speed - 1 / p.without_work["speed"])
        result.append(replace(p, arrival=p.arrival - saved, **(p.without_work or {})))
    return result


def export(plan, routes, vehicle, site, site_id="shackleton-ridge-1"):
    """(the plan for the vehicle as GeoJSON data, notes for the person)."""
    wrong = list(routes[0].problems) + check_faults(plan, routes)
    if wrong:
        raise PlanError("Fix this first:\n" + "\n".join("- " + w for w in wrong))
    for k, stop in enumerate(plan.stops):
        if len(stop.operations) > MAX_EVENTS:
            raise PlanError("Stop %d has more than %d operations." % (k + 1, MAX_EVENTS))
    writer, notes = _Writer(plan, vehicle), []
    main = routes[0].points
    ids = ["p%d" % (k + 1) for k in range(len(main))]
    features = [writer.waypoint(p, "main", k, ids[k], 0) for k, p in enumerate(main)]
    stop_at = {p.stop: k for k, p in enumerate(main) if p.stop is not None}
    paths = [{"id": "main", "role": "primary", "name": "Primary"}]
    if not any(s.safe for s in plan.stops):
        features[0]["properties"]["safe_point"] = True
        notes.append("No stop is marked as a safe place, so the LTV would go back to the start.")
    notes += [NO_WORK % (s.name, item.lower()) for s, item in without_its_work(plan.stops, vehicle)]

    left_out, slower, short = 0, False, []
    for number, route in enumerate(routes[1:], 1):
        for leg in route.changed:
            if len(paths) > MAX_ALTERNATES or route.problems:
                left_out += 1
                continue
            start = next(p.arrival for p in route.points if p.stop == leg)
            *points, end = _plain_leg(route, leg)
            # The way into the stop where it rejoins has one group of settings, for
            # the primary and the alternates: the strictest of them has to count.
            rejoin = features[stop_at[end.stop]]["properties"]
            if end.drive != rejoin["drive"]:
                left_out += 1
                continue
            own = writer.waypoint(end, "main", 0, "", 0, events=False)["properties"]
            slower |= own["speed_m_s"] < rejoin["speed_m_s"]
            before = points[-1] if points else next(p for p in route.points if p.stop == leg)
            far = math.dist((before.x, before.y), (end.x, end.y))
            if own["speed_m_s"] > rejoin["speed_m_s"] and far > 2 * LAST_BIT:
                # Only the last bit has to be as slow as the primary there
                t = LAST_BIT / far
                points.append(replace(end, stop=None, halt=False, fix=False, x=end.x + t * (before.x - end.x),
                                      y=end.y + t * (before.y - end.y),
                                      arrival=end.arrival - LAST_BIT / end.speed))
            if min(rejoin["max_position_error_m"], own["max_position_error_m"]) < (
                    main[stop_at[end.stop]].expected_error - 0.01) and not routes[0].fixes:
                short.append("Primary, into stop %d" % (end.stop + 1))
            for key in ("corridor_m", "max_position_error_m", "speed_m_s"):
                rejoin[key] = min(rejoin[key], own[key])
            path = "alt%d-leg%d" % (number, leg + 1)
            paths.append({"id": path, "role": "alternate",
                          "name": "Alternate %d, stop %d to %d" % (number, leg + 1, end.stop + 1),
                          "leaves_at": ids[stop_at[leg]], "rejoins_at": ids[stop_at[end.stop]]})
            if leg in route.short:
                short.append(paths[-1]["name"])
            features += [writer.waypoint(p, path, k, "a%d-%d-%d" % (number, leg + 1, k + 1), start)
                         for k, p in enumerate(points)]
    if len(paths) > 1 and any(s.on_the_way for s in plan.stops[:-1]):
        notes.append("Work on the way is done on the primary path only, not on alternates.")
    if short:
        notes.append("The position may be further off than allowed on: %s."
                     % "; ".join(dict.fromkeys(short)))
    if routes[0].fixes:
        notes.append("The primary path needs position fixes: see the Routes tab.")
    if not plan.author.strip():
        notes.append("\"Planned by\" is empty, so the plan says Unknown.")
    if left_out:
        notes.append("%d alternate parts do not fit in the plan format and were left out." % left_out)
    if slower:
        notes.append("An alternate needs a slower way into a stop, and the primary shares it. "
                     "Arrival can be later than planned.")
    if len(features) > MAX_WAYPOINTS:
        raise PlanError("The plan has %d waypoints. The limit is %d."
                        % (len(features), MAX_WAYPOINTS))

    segments = []
    for k, stop in enumerate(plan.stops[:-1]):
        first, last = stop_at[k], stop_at[k + 1]
        if main[first + 1].halt:            # the work starts at the turning place
            first += 1
        if main[last - 1].halt and last - 1 > first:
            last -= 1
        for op in stop.on_the_way:
            action = vehicle.action(op.item, op.action)
            segment = {"id": writer.event_id(), "item": op.item, "action": op.action,
                       "end_action": action["end_action"], "values": op.values, "from": ids[first],
                       "to": ids[last], "on_hold": "pause", "needs_go": op.needs_go,
                       "if_fails": "skip" if op.if_fails == "continue" else op.if_fails}
            if "path_accuracy_m" in action:
                segment["corridor_m"] = segment["max_position_error_m"] = action["path_accuracy_m"]
            segments.append(segment)
    if len(segments) > MAX_SEGMENT_EVENTS:
        raise PlanError("There are more than %d kinds of work on the way between stops." % MAX_SEGMENT_EVENTS)

    features.append(_feature("stay_inside", "Polygon", [_simple_ring(site.boundary)],
                             name="Drivable area"))
    for o in site.solid(vehicle):
        features.append(_feature("keep_out", "Polygon",
                                 [_simple_ring(_circle(o.x, o.y, o.radius))], name=o.name[:40]))
    for a in site.areas:
        extra = {"max_time_s": int(a.max_time_s)} if a.kind == "time_limit" else {}
        if a.kind == "caution":
            extra = {"max_speed_m_s": a.max_speed, "needs_go": a.needs_go}
        features.append(_feature(a.kind, "Polygon", [_simple_ring(a.ring)], name=a.name[:40],
                                 **extra))
    faults = []
    for when in FAULTS:
        steps = plan.faults[when]
        respond = [{"do": what, "wait_s": int(wait)}
                   if what == "hold" and k < len(steps) - 1
                   else {"do": what, "tries": DETOUR_TRIES} if what == "detour" else {"do": what}
                   for k, (what, wait) in enumerate(steps)]
        rule = {"when": when, "respond": respond}
        if when == "link_lost":
            rule["after_s"] = int(plan.link_lost_after_s)
        faults.append(rule)
    header = {"format": 1, "id": slug(plan.name), "revision": plan.revision,
              "author": (plan.author.strip() or "Unknown")[:40],
              "created_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
              "site": site_id, "vehicle": {"id": vehicle.id, "revision": vehicle.revision},
              "start": {"not_before_utc": plan.not_before, "not_after_utc": plan.not_after},
              "home": ids[0], "paths": paths, "limits": {}, "segment_events": segments,
              "faults": faults}
    return ({"type": "FeatureCollection", "name": plan.name[:40],
             "crs": {"type": "name", "properties": {"name": MOON}},
             "ltv_plan": header, "features": features}, notes)
