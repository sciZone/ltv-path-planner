# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later
import copy
import itertools
import json
import math
import os

import jsonschema
import numpy as np
import pytest
from conftest import ROOT, at

from route.vehicle_file import PLACES, put
from route import (Area, Beacon, Obstacle, Operation, Options, Plan, PlanError, Site, Stop, Terrain,
                   Vehicle, VehicleError, add_fixes, export, find_routes, without_fixes)
from route.geometry import bearing, inside, nearest
from route.plan import check_faults, fingerprint, first_trip, saved_routes
from route.planner import make_primary, stops_of

FLAT = Terrain(np.zeros((60, 60)), -50.0, 250.0, 5.0)
SCHEMA = os.path.join(ROOT, "plan_format/ltv_plan_format_1.schema.json")


def field(*obstacles, areas=()):
    """A flat 100 m square."""
    return Site([(0, 0), (100, 0), (100, 100), (0, 100)], list(obstacles), list(areas))


def fence(gap, x=50.0):
    """A row of rocks across the field with one opening at y = 50."""
    ys = [y for y in np.arange(0, 101, 1.0) if abs(y - 50) >= gap / 2 + 0.5]
    ys += [50 - gap / 2 - 0.5, 50 + gap / 2 + 0.5]
    return [Obstacle("rock", x, y, 0.5, 0.4) for y in ys]


def body_hits(route, vehicle, obstacles):
    """Drive the route in small steps with the real rectangle, turns included."""
    front, rear, w = vehicle.get("size.front_m"), vehicle.get("size.rear_m"), vehicle.half_width
    nose, hits = route.points[0].heading, []

    def look(x, y, face):
        a = math.radians(face)
        for o in obstacles:
            dx, dy = o.x - x, o.y - y
            along, across = dx * math.sin(a) + dy * math.cos(a), dx * math.cos(a) - dy * math.sin(a)
            off = math.hypot(max(along - front, -rear - along, 0), max(abs(across) - w, 0))
            if off < o.radius:
                hits.append((o.name, x, y))

    for p, q in zip(route.points, route.points[1:]):
        face = bearing((p.x, p.y), (q.x, q.y)) + (180 if q.drive == "reverse" else 0)
        turn = 0 if nose is None else (face - nose + 180) % 360 - 180
        for t in np.linspace(0, 1, 30):
            look(p.x, p.y, face - turn * (1 - t))
        for t in np.linspace(0, 1, int(math.dist((p.x, p.y), (q.x, q.y)) / 0.1) + 2):
            look(p.x + t * (q.x - p.x), p.y + t * (q.y - p.y), face)
        nose = face
    return hits


def changed(vehicle, **values):
    data = copy.deepcopy(vehicle.data)
    for name, value in values.items():
        put(data, PLACES[name.replace("__", ".")], value)
    return Vehicle(data)


def crater_drive():
    return [Stop("Pad", *at(8, 0), heading=270, safe=True,
                 operations=[Operation("lights.head", "on", planned_s=1)]),
            Stop("Rim", *at(58, 0), safe=True,
                 operations=[Operation("navigation", "correct_position", planned_s=30)],
                 on_the_way=[Operation("spectrometer.1", "start_scan", {"every_m": 1.0})]),
            Stop("Drill site", *at(120, 0), operations=[
                Operation("drill.1", "collect_sample", {"depth_m": 0.5}, 900, True, "skip")]),
            Stop("Rim, back", *at(58, 0), safe=True),
            Stop("Parked", *at(8, 0), arrive="back_in", heading=270, safe=True)]


@pytest.fixture(scope="module")
def drive(vehicle, terrain):
    import conftest
    site = getattr(conftest.site, "_fixture_function", None) or conftest.site.__wrapped__
    site = site()
    return find_routes(vehicle, site, terrain, crater_drive()), site


def test_crater_drive_touches_nothing(drive, vehicle):
    routes, site = drive
    assert len(routes) == 3
    for route in routes:
        assert route.problems == []
        assert body_hits(route, vehicle, site.obstacles) == []
        assert route.tightest().gap >= vehicle.get("limits.clearance_m") - 0.01
        assert route.steepest() <= 12.5
        for p in route.points:
            assert not any(inside(p.x, p.y, a.ring) for a in site.keep_outs())


def test_old_reference_route_would_hit(vehicle, terrain, site):
    """The check itself can fail: the hand-drawn route does touch rocks."""
    from types import SimpleNamespace as N
    line = [(8, 0), (22, 0), (33, 0.5), (40, 0.6), (44.5, -0.4), (48, 0.8), (75, 0)]
    points = [N(x=at(*p)[0], y=at(*p)[1], drive="forward", heading=None) for p in line]
    assert {h[0] for h in body_hits(N(points=points), vehicle, site.obstacles)} >= {"test_rock_t1"}


def test_drill_site_is_left_in_reverse(drive):
    """The rock beside it leaves no room to turn."""
    points = drive[0][0].points
    k = next(i for i, p in enumerate(points) if p.stop == 2)
    assert points[k - 1].halt and points[k].drive == "forward"
    assert points[k + 1].drive == "reverse" and points[k + 1].halt
    assert (points[k + 1].x, points[k + 1].y) == (points[k - 1].x, points[k - 1].y)


def test_backs_in_facing_the_right_way(drive):
    last, gate = drive[0][0].points[-1], drive[0][0].points[-2]
    assert last.drive == "reverse" and gate.halt and gate.fix and last.heading == 270
    assert bearing((last.x, last.y), (gate.x, gate.y)) == pytest.approx(270)


def test_narrow_gap_is_driven_straight(vehicle):
    """Room to pass (3.8 m) but not to turn (5.3 m)."""
    rocks = fence(4.4)
    route = find_routes(vehicle, field(*rocks), FLAT,
                        [Stop("a", 20, 50), Stop("b", 80, 55)], Options(alternates=0))[0]
    assert route.problems == [] and body_hits(route, vehicle, rocks) == []
    assert not any(47 < p.x < 53 for p in route.points)


def test_too_narrow_is_refused(vehicle):
    with pytest.raises(PlanError, match="no safe way"):
        find_routes(vehicle, field(*fence(3.4)), FLAT, [Stop("a", 20, 50), Stop("b", 80, 50)])


def test_low_and_high_objects(vehicle):
    def blocked(**size):
        rocks = [Obstacle("beam", 50, y, 0.6, **size) for y in range(0, 101)]
        try:
            find_routes(vehicle, field(*rocks), FLAT, [Stop("a", 20, 50), Stop("b", 80, 50)],
                        Options(alternates=0))
            return False
        except PlanError:
            return True
    assert not blocked(height=0.08)                     # rolls over it
    assert blocked(height=0.3)
    assert not blocked(height=5.0, underside=3.2)       # drives under it
    assert blocked(height=5.0, underside=2.8)           # 2.5 m tall and 0.5 m to spare


def test_vehicle_that_cannot_reverse(vehicle):
    v = changed(vehicle, moves__can_reverse=False)
    with pytest.raises(PlanError, match="cannot reverse"):
        find_routes(v, field(), FLAT, [Stop("a", 20, 50), Stop("b", 80, 50, arrive="back_in")])


def test_always_a_way_out(vehicle):
    """A vehicle that cannot reverse may not enter a gap it cannot turn in."""
    stops = [Stop("a", 20, 50), Stop("b", 80, 50)]
    find_routes(vehicle, field(*fence(4.4)), FLAT, stops, Options(alternates=0))
    v = changed(vehicle, moves__can_reverse=False)
    with pytest.raises(PlanError, match="no safe way"):
        find_routes(v, field(*fence(4.4)), FLAT, stops, Options(alternates=0))
    route = find_routes(v, field(*fence(6)), FLAT, stops, Options(alternates=0))[0]
    assert route.problems == []


def test_steep_ground_is_avoided(vehicle):
    z = np.zeros((60, 60))
    z[25:35, 18:22] = 8.0       # rows from the top; a steep hill around x 40-60, y 75-125
    terrain = Terrain(z, -50.0, 250.0, 5.0)
    site = Site([(0, 0), (100, 0), (100, 200), (0, 200)])
    route = find_routes(vehicle, site, terrain, [Stop("a", 20, 100), Stop("b", 80, 100)],
                        Options(alternates=0))[0]
    assert route.steepest() <= 12.5 and route.distance > 75


def test_straight_work_is_not_routed_around(vehicle):
    trench = Operation("trencher.1", "start_trench")
    stops = [Stop("a", 20, 50, on_the_way=[trench]), Stop("b", 80, 50)]
    route = find_routes(vehicle, field(), FLAT, stops)[0]
    assert len(route.points) == 2 and route.points[1].speed == 0.05
    assert route.points[1].corridor <= 0.1 and any("0.1 m" in w for w in route.warnings)
    with pytest.raises(PlanError, match="must be straight"):
        find_routes(vehicle, field(Obstacle("rock", 50, 51, 0.5, 1)), FLAT, stops)


def test_two_kinds_of_work_on_one_leg(vehicle):
    """The slowest and the most accurate count, for the whole leg."""
    scan, trench = Operation("spectrometer.1", "start_scan"), Operation("trencher.1", "start_trench")
    stops = [Stop("a", 20, 50, on_the_way=[scan, trench]), Stop("b", 80, 50)]
    both = find_routes(vehicle, field(), FLAT, stops)[0]
    assert both.points[1].speed == 0.05 and both.points[1].corridor <= 0.1
    stops[0].on_the_way = [trench]
    one = find_routes(vehicle, field(), FLAT, stops)[0]
    assert both.battery_end < one.battery_end
    stops[0].on_the_way = [scan, trench]
    data, _ = export(Plan(stops=stops, faults={**Plan().faults, "obstacle": [["hold", 0]]}),
                     [both], vehicle, field())
    segments = data["ltv_plan"]["segment_events"]
    assert [s["item"] for s in segments] == ["spectrometer.1", "trencher.1"]
    assert len({(s["from"], s["to"]) for s in segments}) == 1


def off(route):
    return [w for w in route.warnings if "position may be" in w or "cannot be enough" in w]


@pytest.mark.parametrize("scan, most", [(False, 8), (True, 12)])
def test_added_position_fixes_are_enough_at_once(vehicle, terrain, site, scan, most):
    """Also on a long way where an instrument asks for an accurate position."""
    way = [Operation("spectrometer.1", "start_scan", {"every_m": 1.0})] if scan else []
    stops = [Stop("Pad", *at(8, 0), on_the_way=way), Stop("Drill site", *at(120, 0), operations=[
        Operation("drill.1", "collect_sample", {"depth_m": 0.5}, 900)]),
             Stop("Pad", *at(8, 0), arrive="back_in")]
    before = copy.deepcopy(stops)
    one = Options(alternates=0)
    assert off(find_routes(vehicle, site, terrain, stops, one)[0])
    fixed = add_fixes(vehicle, site, terrain, stops, one)
    route = find_routes(vehicle, site, terrain, fixed, one)[0]
    assert route.problems == [] and off(route) == [] and route.fixes == []
    assert len(stops) < len(fixed) <= len(stops) + most
    # No two at one place, though the way out and the way back may meet
    for a, b in zip(fixed, fixed[1:]):
        assert math.dist((a.x, a.y), (b.x, b.y)) > 1
    # All go again, and what a person put in stays
    assert stops == before == without_fixes(fixed)


def test_alternates_pass_by_the_added_fixes(vehicle, terrain, site):
    stops = [Stop("Pad", *at(8, 0)), Stop("Drill site", *at(120, 0)),
             Stop("Pad", *at(8, 0), arrive="back_in")]
    fixed = add_fixes(vehicle, site, terrain, stops)
    drill = next(k for k, s in enumerate(fixed) if s.name == "Drill site")
    routes = find_routes(vehicle, site, terrain, fixed)
    assert stops_of(routes[0]) == list(range(len(fixed))) and len(routes) == 3
    for route in routes[1:]:
        assert route.changed == [0, drill] and stops_of(route) == [0, drill, len(fixed) - 1]
        assert body_hits(route, vehicle, site.solid(vehicle)) == []
    data, notes = export(Plan(author="Me", stops=fixed), routes, vehicle, site)
    jsonschema.validate(data, json.load(open(SCHEMA)))
    points = {f["properties"]["id"]: f["properties"] for f in data["features"]
              if f["properties"]["kind"] == "waypoint"}
    alternates = data["ltv_plan"]["paths"][1:]
    assert len(alternates) == 4 and not any("left out" in n for n in notes)
    assert {points[p["rejoins_at"]]["name"] for p in alternates} == {"Drill site", "Pad"}
    # They have fixes of their own
    assert not any("position" in n for n in notes)
    for route in routes:
        assert route.problems == [] and off(route) == []

    # As the primary, one takes the plan's stops for fixes away
    swapped, left = make_primary(vehicle, site, terrain, fixed, Options(), routes, 1)
    assert left == without_fixes(fixed) and swapped[0].picked
    assert [stops_of(r) for r in swapped] == [[0, 1, 2]] * 3
    assert swapped[0].distance == pytest.approx(routes[1].distance)
    assert swapped[1].distance == pytest.approx(routes[0].distance)
    assert not any("stop %d " % (k + 1) in w for w in off(swapped[0]) for k in range(3, 20))
    assert not any(p.fix and not p.halt for p in swapped[0].points)
    data, notes = export(Plan(author="Me", stops=left), swapped, vehicle, site)
    jsonschema.validate(data, json.load(open(SCHEMA)))
    assert any("primary path needs position fixes" in n for n in notes)


def worst_shortfall(data, vehicle):
    """Drive the exported file on every choice of paths, and return by how much
    the position is ever further off than the leg allows. Uses the file alone."""
    best, drift = vehicle.get("position.best_error_m"), vehicle.get("position.drift_pct") / 100
    points = [(f["properties"], f["geometry"]["coordinates"]) for f in data["features"]
              if f["properties"]["kind"] == "waypoint"]
    on = {p["id"]: sorted((q for q in points if q[0]["path"] == p["id"]), key=lambda q: q[0]["order"])
          for p in data["ltv_plan"]["paths"]}
    main = on["main"]
    place = {p["id"]: k for k, (p, _) in enumerate(main)}
    parts = {}
    for p in data["ltv_plan"]["paths"][1:]:
        parts.setdefault(place[p["leaves_at"]], []).append((place[p["rejoins_at"]], on[p["id"]]))
    worst, choices = -math.inf, itertools.product(*[[None, *v] for v in parts.values()])
    for choice in choices:
        way, k = [main[0]], 0
        taken = dict(zip(parts, choice))
        while k < len(main) - 1:
            if taken.get(k):
                end, own = taken[k]
                way, k = way + own + [main[end]], end
            else:
                way, k = way + [main[k + 1]], k + 1
        since = 0.0
        for (_, a), (p, b) in zip(way, way[1:]):
            since += math.dist(a, b)
            worst = max(worst, best + drift * since - p["max_position_error_m"])
            if any(e["action"] == "correct_position" for e in p["events"]):
                since = 0.0
    return worst


@pytest.mark.parametrize("scan, stop_fixes", [(False, False), (True, False), (True, True)])
def test_every_choice_of_paths_keeps_to_the_position_allowed(vehicle, terrain, site, scan, stop_fixes):
    fix = [Operation("navigation", "correct_position", planned_s=30)] if stop_fixes else []
    way = [Operation("spectrometer.1", "start_scan", {"every_m": 1.0})] if scan else []
    stops = [Stop("Pad", *at(8, 0), on_the_way=way), Stop("Drill site", *at(120, 0), operations=fix),
             Stop("Rim", *at(58, -12)), Stop("Pad", *at(8, 0), arrive="back_in")]
    plain = find_routes(vehicle, site, terrain, stops)
    data, notes = export(Plan(author="Me", stops=stops), plain, vehicle, site)
    assert any("primary path needs position fixes" in n for n in notes)
    assert worst_shortfall(data, vehicle) > 0.5         # the check does find it
    fixed = add_fixes(vehicle, site, terrain, stops)
    data, notes = export(Plan(author="Me", stops=fixed), find_routes(vehicle, site, terrain, fixed),
                         vehicle, site)
    jsonschema.validate(data, json.load(open(SCHEMA)))
    assert len(data["ltv_plan"]["paths"]) > 2 and not any("position" in n for n in notes)
    assert worst_shortfall(data, vehicle) < 0.01


def test_fixes_leave_a_reserve(vehicle, terrain, site):
    """This plan held 4 m before its first stop in the simulator, after a wheel spun."""
    stops = [Stop("Pad", *at(8, 0)), Stop("North ridge", *at(50, 28)), Stop("East lookout", *at(85, 18)),
             Stop("South flat", *at(62, -22)), Stop("Pad", *at(8, 0), arrive="back_in")]
    drifts = changed(vehicle, position__drift_pct=2.0)
    before = find_routes(vehicle, site, terrain, stops, Options(alternates=0))[0]
    assert before.fixes and any("position fix" in w for w in before.warnings)
    stops = add_fixes(vehicle, site, terrain, stops)
    routes = find_routes(vehicle, site, terrain, stops)
    assert routes[0].fixes == [] and off(routes[0]) == []
    assert [s.name for s in stops][1] == "Position fix"
    # Nothing is further off than allowed when the position drifts a third faster
    data, notes = export(Plan(author="Me", stops=stops), routes, vehicle, site)
    assert len(routes) > 1 and not any("position" in n for n in notes)
    assert worst_shortfall(data, drifts) < 0.01


def test_corrects_the_position_where_it_turns_to_back_in(vehicle, terrain, site):
    stops = [Stop("Pad", *at(8, 0)), Stop("Rim", *at(58, -12)), Stop("Pad", *at(8, 0), arrive="back_in")]
    routes = find_routes(vehicle, site, terrain, stops)
    data, _ = export(Plan(author="Me", stops=stops), routes, vehicle, site)
    jsonschema.validate(data, json.load(open(SCHEMA)))
    points = [f["properties"] for f in data["features"] if f["properties"]["kind"] == "waypoint"]
    into = [p for p in data["ltv_plan"]["paths"][1:] if p["rejoins_at"] == next(
        q["id"] for q in reversed(points) if q["path"] == "main" and q["stop"])]
    assert into
    for path in ["main"] + [p["id"] for p in into]:
        turn = [p for p in points if p["path"] == path and p["name"] == "Turning place"][-1]
        assert turn["stop"] and [(e["item"], e["action"]) for e in turn["events"]] == [
            ("navigation", "correct_position")]
    # It stays when another route becomes the primary, and the search is not needed again
    swapped, _ = make_primary(vehicle, site, terrain, stops, Options(), routes, 1)
    assert all(sum(p.fix and p.halt for p in r.points) == 1 for r in swapped)
    # A vehicle that cannot correct its position just turns
    blind = copy.deepcopy(vehicle.data)
    for item in blind["items"]:
        item["actions"] = [a for a in item["actions"] if a["id"] != "correct_position"]
    blind = Vehicle(blind)
    route = find_routes(blind, site, terrain, stops, Options(alternates=0))[0]
    assert not any(p.fix for p in route.points)


def test_added_fixes_leave_the_route_as_it_is(vehicle, terrain, site):
    """No new bends, and none at a fix: turning on a slope makes the LTV slide."""
    stops = [Stop("Pad", *at(8, 0)), Stop("Drill site", *at(120, 0)),
             Stop("Pad", *at(8, 0), arrive="back_in")]
    one = Options(alternates=0)
    fixed = add_fixes(vehicle, site, terrain, stops, one)
    before = find_routes(vehicle, site, terrain, stops, one)[0]
    after = find_routes(vehicle, site, terrain, fixed, one)[0]
    assert after.distance == pytest.approx(before.distance, abs=0.1)
    bends = {(round(p.x, 1), round(p.y, 1)) for p in before.points}
    mine = [p for p in after.points if p.stop is not None and fixed[p.stop].name == "Position fix"]
    assert mine and {(round(p.x, 1), round(p.y, 1)) for p in after.points if p not in mine} == bends
    for p in mine:
        k = after.points.index(p)
        a, b = after.points[k - 1], after.points[k + 1]
        assert (p.x, p.y) in ((a.x, a.y), (b.x, b.y)) or abs(
            (bearing((a.x, a.y), (p.x, p.y)) - bearing((p.x, p.y), (b.x, b.y)) + 180) % 360 - 180) < 1


def test_turns_on_flatter_ground_where_it_can(vehicle, terrain, site):
    zone = Area("Zone", "keep_out", [at(60, -22), at(45, -20), at(41, -15), at(42, -5), at(57, -4)])
    site = Site(site.boundary, site.obstacles, site.areas + [zone], site.base)
    route = find_routes(vehicle, site, terrain, [Stop("Pad", *at(8, 0)), Stop("Drill site", *at(120, 0))],
                        Options(alternates=0))[0]
    corners = [p for p in route.points[1:-1] if not p.halt]
    assert corners and max(float(terrain.slope(p.x, p.y)) for p in corners) < 6
    assert route.steepest() < 11.5      # and not by climbing nearer to the limit


def test_a_fix_that_a_person_put_in_stays(vehicle):
    fix = Operation("navigation", "correct_position", planned_s=30)
    mine = [Stop("a", 5, 50), Stop("My fix", 30, 50, operations=[fix]), Stop("b", 95, 50)]
    assert without_fixes(mine) == mine
    # One from an earlier version of the planner, which did not mark them
    old = mine[:2] + [Stop("Position fix", 60, 50, operations=[fix])] + mine[2:]
    assert without_fixes(old) == mine


def test_a_fix_that_cannot_help_is_not_suggested(vehicle):
    v = changed(vehicle, position__best_error_m=3)
    route = find_routes(v, field(), FLAT, [Stop("a", 5, 50), Stop("b", 95, 50)])[0]
    assert route.fixes == [] and any("cannot be enough" in w for w in route.warnings)


def test_lane_is_twice_the_vehicle_width(vehicle):
    route = find_routes(vehicle, field(), FLAT, [Stop("a", 20, 50), Stop("b", 80, 50)])[0]
    lane = 2 * (vehicle.half_width + route.points[-1].corridor)
    assert lane == pytest.approx(2 * vehicle.get("size.width_m"))


def test_beacon_and_fix_reduce_the_position_error(vehicle):
    stops = [Stop("a", 5, 50), Stop("b", 95, 50)]
    site = field()
    plain = find_routes(vehicle, site, FLAT, stops)[0].points[-1].expected_error
    site.beacons.append(Beacon(90, 50, 20, 0.02))
    assert plain > 1 and find_routes(vehicle, site, FLAT, stops)[0].points[-1].expected_error == 0.02


def test_caution_area_is_slow_and_avoided(vehicle):
    debris = Area("Debris", "caution", [(45, 40), (55, 40), (55, 60), (45, 60)], max_speed=0.1)
    stops = [Stop("a", 20, 50), Stop("b", 80, 50)]
    around = find_routes(vehicle, field(areas=[debris]), FLAT, stops, Options(alternates=0))[0]
    assert around.cautions == [] and around.distance > 60
    debris.ring = [(45, 0), (55, 0), (55, 100), (45, 100)]
    through = find_routes(vehicle, field(areas=[debris]), FLAT, stops, Options(alternates=0))[0]
    assert through.cautions == ["Debris"]
    assert min(p.speed for p in through.points[1:]) == 0.1


def test_more_room_beside_a_boulder(vehicle):
    stops = [Stop("a", 20, 50), Stop("b", 80, 50)]
    rocks = fence(4.4)
    find_routes(vehicle, field(*rocks), FLAT, stops, Options(alternates=0))
    for r in rocks:
        r.height = 1.5
    with pytest.raises(PlanError):
        find_routes(vehicle, field(*rocks), FLAT, stops, Options(alternates=0))


def test_time_battery_and_radio_limits(vehicle):
    shade = Area("Shade", "time_limit", [(40, 0), (60, 0), (60, 100), (40, 100)], 30)
    site = field(areas=[shade])
    site.base = (5, 5, 6.0)
    v = changed(vehicle, power__battery_wh=20, radio__range_m=60)
    route = find_routes(v, site, FLAT, [Stop("a", 20, 50), Stop("b", 90, 50)])[0]
    text = " ".join(route.problems + route.warnings)
    assert "minutes in Shade" in text and "battery ends" in text and "local radio" in text
    with pytest.raises(PlanError):
        find_routes(v, site, FLAT, [Stop("a", 20, 50), Stop("b", 90, 50)],
                    Options(stay_in_contact=True))


def test_radio_does_not_go_through_a_hill():
    z = np.zeros((60, 60))
    z[:, 20] = 20.0             # a ridge at x = 50 to 55
    heard = Terrain(z, -50.0, 250.0, 5.0).in_contact([30, 90], [100, 100], 2.5, (10, 100, 6), 500)
    assert list(heard) == [True, False]


def test_export_fits_the_draft_format(drive, vehicle):
    routes, site = drive
    plan = Plan("Crater ice sample", "Tester", stops=crater_drive())
    plan.faults["obstacle"].insert(0, ["detour", 0])
    plan.stops[0].detour = 2.0
    corner = at(300, 200)
    site.areas += [Area("Dark", "time_limit", [corner, at(310, 200), at(310, 210)], 600),
                   Area("Debris", "caution", [corner, at(290, 200), at(290, 210)], 0, 0.2, True)]
    data, notes = export(plan, routes, vehicle, site)
    jsonschema.validate(data, json.load(open(SCHEMA)))
    header = data["ltv_plan"]
    waypoints = {f["properties"]["id"]: f["properties"] for f in data["features"]
                 if f["properties"]["kind"] == "waypoint"}
    assert len(waypoints) == sum(f["properties"]["kind"] == "waypoint" for f in data["features"])
    assert len(header["paths"]) == 5 and notes
    for path in header["paths"][1:]:
        a, b = waypoints[path["leaves_at"]], waypoints[path["rejoins_at"]]
        assert a["stop"] and b["stop"] and a["order"] < b["order"] and a["path"] == "main"
        mine = [w for w in waypoints.values() if w["path"] == path["id"]]
        times = [w["planned_arrival_s"] for w in sorted(mine, key=lambda w: w["order"])]
        assert times == sorted(times) and times
    segment = header["segment_events"][0]
    assert waypoints[segment["from"]]["order"] < waypoints[segment["to"]]["order"]
    assert segment["end_action"] == "stop_scan" and segment["corridor_m"] == 0.5
    times = [w["planned_arrival_s"] for w in waypoints.values() if w["path"] == "main"]
    assert times == sorted(times)


def test_fault_rules_are_checked(drive):
    plan = Plan(stops=crater_drive())
    routes = drive[0]
    assert check_faults(plan, routes) == []
    assert any("no alternate" in w for w in check_faults(plan, routes[:1]))
    plan.faults["tilt_high"] = [["return_home", 0]]
    plan.faults["obstacle"] = [["hold", 0], ["detour", 0]]
    assert len(check_faults(plan, routes)) == 4


def test_a_plan_with_problems_is_not_exported(drive, vehicle):
    routes, site = drive
    bad = copy.deepcopy(routes)
    bad[0].problems.append("It passes 0.1 m from a rock.")
    with pytest.raises(PlanError, match="0.1 m"):
        export(Plan(stops=crater_drive()), bad, vehicle, site)


def test_the_strictest_settings_count_where_an_alternate_rejoins(vehicle, terrain, site):
    stops = [Stop("Pad", *at(8, 0)), Stop("Drill site", *at(120, 0)),
             Stop("Pad", *at(8, 0), arrive="back_in")]
    routes = find_routes(vehicle, site, terrain, stops)
    data, notes = export(Plan(stops=stops), routes, vehicle, site)
    points = {f["properties"]["id"]: f["properties"] for f in data["features"]
              if f["properties"]["kind"] == "waypoint"}
    shared = 0
    for path in data["ltv_plan"]["paths"][1:]:
        number, leg = (int(n) for n in path["id"][3:].split("-leg"))
        end = next(p for p in routes[number].points if p.stop == leg)
        rejoin, shared = points[path["rejoins_at"]], shared + 1
        assert rejoin["corridor_m"] <= end.corridor and rejoin["speed_m_s"] <= end.speed + 1e-3
        assert rejoin["max_position_error_m"] <= end.position_error and rejoin["drive"] == end.drive
    assert shared
    # Nobody marked a safe place: the start is one
    assert points["p1"]["safe_point"] and any("back to the start" in n for n in notes)
    stops[1].safe = True
    data, notes = export(Plan(stops=stops), routes, vehicle, site)
    assert not data["features"][0]["properties"]["safe_point"] and not any("start" in n for n in notes)


def test_alternates_do_not_carry_the_speed_of_the_work(vehicle):
    """The scan is done on the primary only. An alternate drives at its own speed."""
    scan = Operation("spectrometer.1", "start_scan", {"every_m": 1.0})
    site = field(Obstacle("rock", 50, 50, 1, 0.5))
    legs = {}
    for way in ([], [scan]):
        stops = [Stop("a", 20, 50, on_the_way=way), Stop("b", 80, 50)]
        plan = Plan(author="Me", stops=stops)
        data, notes = export(plan, find_routes(vehicle, site, FLAT, stops), vehicle, site)
        jsonschema.validate(data, json.load(open(SCHEMA)))
        assert any("primary path only" in n for n in notes) == bool(way)
        points = [f["properties"] | {"xy": f["geometry"]["coordinates"]} for f in data["features"]
                  if f["properties"]["kind"] == "waypoint"]
        legs[bool(way)] = [[p for p in points if p["path"] == path["id"]]
                           for path in data["ltv_plan"]["paths"]] + [points]
    assert {p["speed_m_s"] for p in legs[True][0][1:]} == {0.2}
    alternate, plain = legs[True][1], legs[False][1]
    assert alternate[0]["speed_m_s"] > 0.2 and alternate[-1]["speed_m_s"] > 0.2
    # Only the last metre is at the speed of the stop that both share
    end = next(p for p in legs[True][-1] if p["name"] == "b")
    assert math.dist(alternate[-1]["xy"], end["xy"]) == pytest.approx(1, abs=0.02)
    assert end["speed_m_s"] == 0.2
    keys = ("xy", "speed_m_s", "corridor_m", "max_position_error_m", "detour_m")
    # A fix of its own can be on one of them only
    alternate, plain = ([p for p in way if p["name"] != "Position fix"] for way in (alternate, plain))
    for with_work, without in zip(alternate, plain):
        assert all(with_work[k] == without[k] for k in keys)
        assert abs(with_work["planned_arrival_s"] - without["planned_arrival_s"]) <= 1


def test_an_alternate_has_room_on_its_way_back_to_the_primary(vehicle):
    """Rocks beside the end that only the alternates pass closely."""
    site = field(Obstacle("r1", 74, 56, 1, 0.5), Obstacle("r2", 74, 44, 1, 0.5))
    stops = [Stop("a", 20, 50), Stop("b", 80, 50)]
    data, _ = export(Plan(stops=stops), find_routes(vehicle, site, FLAT, stops), vehicle, site)
    points = [f for f in data["features"] if f["properties"]["kind"] == "waypoint"]
    end = next(f for f in points if f["properties"]["name"] == "b")
    p = end["properties"]
    need = vehicle.half_width + p["corridor_m"] + p["max_position_error_m"]
    alternates = data["ltv_plan"]["paths"][1:]
    assert alternates
    for path in alternates:
        last = max((f for f in points if f["properties"]["path"] == path["id"]),
                   key=lambda f: f["properties"]["order"])
        room, _ = nearest(last["geometry"]["coordinates"], end["geometry"]["coordinates"],
                          site.solid(vehicle), site.keep_outs(), site.boundary, {})
        assert room >= need - 0.01


def light_power(vehicle, *actions):
    """W more than without any lights, on the way from a to b."""
    def used(operations):
        stops = [Stop("a", 20, 50, operations=operations), Stop("b", 80, 50)]
        return 100 - find_routes(vehicle, field(), FLAT, stops, Options(alternates=0))[0].battery_end

    work = [Operation("lights." + a.split()[0], a.split()[1]) for a in actions]
    wh = vehicle.get("power.battery_wh")
    hours = find_routes(vehicle, field(), FLAT, [Stop("a", 20, 50), Stop("b", 80, 50)],
                        Options(alternates=0))[0].duration / 3600
    return (used(work) - used([])) / 100 * wh / hours


@pytest.mark.parametrize("actions, watts", [
    (["side on"], 40), (["side on", "port on"], 40), (["port on", "side on"], 40),
    (["side on", "port off"], 20), (["port on", "starboard on", "side off"], 0),
    (["port on", "starboard on", "rear on"], 80), (["head on", "head on"], 60), (["port off"], 0)])
def test_lights_that_overlap_count_once(vehicle, actions, watts):
    assert light_power(vehicle, *actions) == pytest.approx(watts, abs=0.1)


def test_rear_lights_are_on_in_reverse(vehicle):
    data = copy.deepcopy(vehicle.data)
    next(i for i in data["items"] if i["id"] == "lights.rear")["on_in_reverse"] = False
    without = Vehicle(data)

    def end(v, *operations):
        stops = [Stop("a", 20, 50, operations=list(operations)), Stop("b", 80, 50, arrive="back_in")]
        route = find_routes(v, field(), FLAT, stops, Options(alternates=0))[0]
        assert not any(s.operations for s in stops[1:])
        return route
    plain, lit = end(without), end(vehicle)
    metres = sum(math.dist((a.x, a.y), (b.x, b.y)) for a, b in zip(lit.points, lit.points[1:])
                 if b.drive == "reverse")
    hours = metres / vehicle.get("speeds.reverse_m_s") / 3600
    used = (plain.battery_end - lit.battery_end) / 100 * vehicle.get("power.battery_wh")
    assert metres > 1 and used == pytest.approx(40 * hours, rel=0.01)
    on = Operation("lights.rear", "on")     # already on: not counted twice
    assert end(vehicle, on).battery_end == pytest.approx(end(without, on).battery_end)


def test_an_item_whose_part_is_missing_is_refused(vehicle):
    broken = copy.deepcopy(vehicle.data)
    broken["items"] = [i for i in broken["items"] if i["id"] != "lights.port"]
    with pytest.raises(VehicleError, match="lights.port"):
        Vehicle(broken)


def test_draft_is_saved_and_opened(tmp_path):
    plan = Plan("Crater", stops=crater_drive(),
                areas=[Area("Mine", "keep_out", [[0, 0], [1, 0], [1, 1]])])
    plan.save(tmp_path / "a.json")
    assert Plan.load(tmp_path / "a.json") == plan
    (tmp_path / "b.json").write_text('{"type": "FeatureCollection"}')
    with pytest.raises(PlanError):
        Plan.load(tmp_path / "b.json")


def test_plan_from_the_first_version_still_opens(tmp_path):
    plan = Plan("Crater", stops=crater_drive())
    plan.save(tmp_path / "a.json")
    data = json.loads((tmp_path / "a.json").read_text())
    for stop in data["stops"]:
        stop["on_the_way"] = stop["on_the_way"][0] if stop["on_the_way"] else None
    (tmp_path / "a.json").write_text(json.dumps(data))
    assert Plan.load(tmp_path / "a.json") == plan


def test_routes_are_kept_with_the_plan(tmp_path, vehicle, terrain, site):
    plan = Plan("Crater", stops=crater_drive())
    routes = find_routes(vehicle, site, terrain, plan.stops, plan.options)
    mark = fingerprint(plan, vehicle, site, terrain)
    plan.save(tmp_path / "a.json", routes, mark)
    again = Plan.load(tmp_path / "a.json")
    assert again == plan and saved_routes(tmp_path / "a.json") == (routes, mark)
    # A name does not matter to the routes. A place, the vehicle and the map do.
    again.stops[1].name = "Another name"
    assert fingerprint(again, vehicle, site, terrain) == mark
    again.stops[1].x += 1
    assert fingerprint(again, vehicle, site, terrain) != mark
    assert fingerprint(plan, changed(vehicle, limits__max_tilt_deg=12), site, terrain) != mark
    moved = copy.deepcopy(site)
    moved.obstacles[0].x += 1
    assert fingerprint(plan, vehicle, moved, terrain) != mark
    plan.save(tmp_path / "a.json")
    assert saved_routes(tmp_path / "a.json") == ([], "")


def test_vehicle_file(vehicle):
    assert vehicle.is_guess("limits.max_tilt_deg") and not vehicle.is_guess("size.width_m")
    mine = vehicle.changed("limits.max_tilt_deg", 20)
    assert mine.revision == vehicle.revision + 1 and not mine.is_guess("limits.max_tilt_deg")
    with pytest.raises(VehicleError):
        vehicle.changed("limits.max_tilt_deg", 90)


def test_the_first_trip_drills_and_can_be_driven(vehicle, terrain, site):
    stops = first_trip(at(8, 0), at(120, 0), vehicle)
    work = stops[1].operations[0]
    assert (work.item, work.action, work.needs_go) == ("drill.1", "collect_sample", True)
    assert work.values == {"depth_m": 0.5} and work.planned_s == 900
    routes = find_routes(vehicle, site, terrain, stops)
    assert routes[0].problems == [] and not any("has no work" in w for w in routes[0].warnings)
    data, notes = export(Plan("Crater trip", stops=stops), routes, vehicle, site)
    there = next(f["properties"] for f in data["features"] if f["properties"].get("name") == "Drill site")
    assert there["drive"] == "reverse" and there["events"][0]["item"] == "drill.1"
    assert not any("has no work" in n for n in notes)


def test_a_drill_site_without_drilling_is_pointed_out(vehicle):
    stops = [Stop("Pad", 10, 50), Stop("Drill site", 60, 50, operations=[
        Operation("navigation", "correct_position", planned_s=30)]), Stop("Old drills", 80, 50)]
    routes = find_routes(vehicle, field(), FLAT, stops, Options(alternates=0))
    found = [w for w in routes[0].warnings if "has no work" in w]
    assert len(found) == 1 and "Drill site has no work for the drill" in found[0]
    plan = Plan("x", stops=stops)
    plan.faults["obstacle"] = [["hold", 0]]
    notes = export(plan, routes, vehicle, field())[1]
    assert found[0] in notes


def test_the_first_trip_without_a_drill():
    assert first_trip((0, 0), (9, 9))[1].operations == []
