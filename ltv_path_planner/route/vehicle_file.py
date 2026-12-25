# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later OR Apache-2.0
"""The vehicle file: what one vehicle is and what it can do.

One JSON file per vehicle, of any type: a part common to all, one section for its
type (surface, satellite, aircraft), its sensors, its equipment, and the hosted
payloads and attachments it carries, each of which has a file of its own. vehicles/README.md
explains it and vehicles/vehicle_format_2.schema.json has the rules.

Other programs have copies of this file, so it uses nothing but Python itself.
"""

import copy
import fnmatch
import json
import os

FORMAT = 2
SECTIONS = {"surface": "surface", "satellite": "satellite", "aircraft": "aircraft",
            "ground_equipment": None, "hosted_payload": None, "attachment": None}
TYPE_NAMES = {"surface": "a surface vehicle", "satellite": "a satellite", "aircraft": "an aircraft",
              "ground_equipment": "ground equipment", "hosted_payload": "a hosted payload",
              "attachment": "an attachment"}
CARRIED = {"hosted_payloads": "hosted_payload", "attachments": "attachment"}     # lists: type
LABELS = ("measured", "data sheet", "estimated", "guessed")
MOON_GRAVITY = 1.62         # m/s2

# What the planner and the route follower call a value, and where format 2 has it.
# These names are those of format 1.
PLACES = {
    "size.front_m": "size.front_m", "size.rear_m": "size.rear_m",
    "size.width_m": "size.width_m", "size.height_m": "size.height_m",
    "size.wheelbase_m": "surface.wheelbase_m", "size.track_m": "surface.track_m",
    "size.ground_clearance_m": "surface.ground_clearance_m",
    "moves.can_reverse": "surface.can_reverse",
    "moves.can_turn_in_place": "surface.can_turn_in_place",
    "limits.max_tilt_deg": "surface.max_tilt_deg",
    "limits.lean_per_slope": "surface.lean_per_slope",
    "limits.dark_stay_min": "surface.dark_stay_min",
    "limits.max_step_m": "surface.max_step_m",
    "limits.turn_slope_deg": "surface.turn_slope_deg",
    "limits.clearance_m": "surface.clearance_m",
    "limits.boulder_height_m": "surface.boulder_height_m",
    "limits.boulder_clearance_m": "surface.boulder_clearance_m",
    "limits.overhead_clearance_m": "surface.overhead_clearance_m",
    "limits.rock_stop_m": "surface.rock_stop_m",
    "limits.min_battery_pct": "power.min_battery_pct",
    "speeds.cruise_m_s": "surface.cruise_m_s", "speeds.careful_m_s": "surface.careful_m_s",
    "speeds.reverse_m_s": "surface.reverse_m_s", "speeds.turn_deg_s": "surface.turn_deg_s",
    "speeds.braking_m_s2": "surface.braking_m_s2",
    "power.battery_wh": "power.battery_wh", "power.electronics_w": "power.electronics_w",
    "power.mass_kg": "size.mass_kg", "power.rolling": "surface.rolling",
    "power.efficiency": "surface.efficiency", "power.scrub_m": "surface.scrub_m",
    "radio.range_m": "radios.0.range_m", "radio.antenna_height_m": "radios.0.antenna_height_m",
    "radio.lost_after_s": "radios.0.lost_after_s",
    "lane.widths": "defaults.lane_widths",
    "position.best_error_m": "surface.best_error_m", "position.drift_pct": "surface.drift_pct",
}


class VehicleFileError(ValueError):
    pass


def read(path):
    """The file as it is, checked for being a vehicle file at all."""
    try:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
    except (OSError, ValueError) as error:
        raise VehicleFileError("Cannot read the vehicle file: %s" % error) from error
    if not isinstance(data, dict) or data.get("format") not in (1, FORMAT):
        raise VehicleFileError("%s is not a vehicle file of format 1 or 2." % os.path.basename(path))
    return data


def look_up(data, place):
    """The value at a dotted place, None if there is none. Numbers count entries of lists."""
    for part in place.split("."):
        if isinstance(data, list):
            data = data[int(part)] if part.isdigit() and int(part) < len(data) else None
        else:
            data = data.get(part) if isinstance(data, dict) else None
    return data


def put(data, place, value):
    *way, last = place.split(".")
    for part in way:
        data = data[int(part)] if isinstance(data, list) else data.setdefault(part, {})
    data[last] = value


def basis(data, place):
    """How good the number at a place is, one of LABELS, or None if the file does
    not say. An exact name counts before a pattern with *."""
    if data.get("format") == 1:
        return "guessed" if any(fnmatch.fnmatchcase(place, g) for g in data.get("guessed", ())) else None
    known = data.get("basis", {})
    found = known.get(place) or next(
        (known[k] for k in known if "*" in k and fnmatch.fnmatchcase(place, k)), None)
    return found and found["label"]


def driving_view(data):
    """What planning and driving need, in the groups of format 1, from a file of
    either format. Only surface vehicles have it."""
    if data["format"] == 1:
        return data
    if data.get("type") != "surface":
        raise VehicleFileError("%s is %s. Routes can be planned and driven only for a surface vehicle."
                               % (data.get("name", "This"), TYPE_NAMES.get(data.get("type"), "of an unknown type")))
    view = {k: data.get(k) for k in ("format", "id", "revision", "name", "items")}
    for name, place in PLACES.items():
        value = look_up(data, place)
        if value is not None:
            group, key = name.split(".")
            view.setdefault(group, {})[key] = value
    return view


# -- what a schema cannot check -------------------------------------------------
def mistakes(data):
    """What is wrong with a format 2 file that follows the schema: sentences."""
    found = []
    section = SECTIONS.get(data["type"])
    for name in filter(None, SECTIONS.values()):
        if (name in data) != (name == section):
            found.append("It is %s, so it %s a section \"%s\"." % (
                TYPE_NAMES[data["type"]], "needs" if name == section else "cannot have", name))
    if data["type"] == "surface" and not data.get("radios"):
        found.append("A surface vehicle needs at least one radio.")
    for group in ("radios", "computers", "sensors", "items", "attachment_points", *CARRIED):
        ids = [entry["id"] for entry in data.get(group, ())]
        found += ["%s has \"%s\" twice." % (group, i) for i in sorted(set(ids)) if ids.count(i) > 1]
    models = data.get("sensor_models", {})
    found += ["The sensor \"%s\" is of a model that the file does not describe, \"%s\"."
              % (s["id"], s["model"]) for s in data.get("sensors", ()) if s["model"] not in models]
    points = {p["id"] for p in data.get("attachment_points", ())}
    found += ["%s: the vehicle has no attachment point \"%s\"." % (a["name"], a["point"])
              for a in data.get("attachments", ()) if "point" in a and a["point"] not in points]
    names = [m["configuration"] for m in data.get("mass_properties", ())]
    found += ["Two sets of mass properties are called \"%s\"." % n
              for n in sorted(set(names)) if names.count(n) > 1]
    found += ["The moments of inertia for \"%s\" are not possible for a real object."
              % m["configuration"] for m in data.get("mass_properties", ())
              if "ixx" in m and not possible_inertia(m)]
    return found


def possible_inertia(m):
    """Is there an object with this inertia? Its matrix J must be positive, and so
    must J's half trace less J: no moment is more than the other two together."""
    j = [[m["ixx"], m.get("ixy", 0), m.get("ixz", 0)],
         [m.get("ixy", 0), m["iyy"], m.get("iyz", 0)],
         [m.get("ixz", 0), m.get("iyz", 0), m["izz"]]]
    half = (j[0][0] + j[1][1] + j[2][2]) / 2
    other = [[(half if r == c else 0) - j[r][c] for c in range(3)] for r in range(3)]

    def positive(a, least):
        two = [a[p][p] * a[q][q] - a[p][q] ** 2 for p, q in ((0, 1), (0, 2), (1, 2))]
        three = (a[0][0] * (a[1][1] * a[2][2] - a[1][2] ** 2)
                 - a[0][1] * (a[0][1] * a[2][2] - a[1][2] * a[0][2])
                 + a[0][2] * (a[0][1] * a[1][2] - a[1][1] * a[0][2]))
        return (min(a[0][0], a[1][1], a[2][2]) >= least * half
                and min(two) >= least * half ** 2 and three >= least * half ** 3)
    return half > 0 and positive(j, 0) and positive(other, -1e-9)


# -- hosted payloads and attachments ---------------------------------------------
def carried(data, folder):
    """[(entry in the host's list, its own file or None, what is wrong)].
    folder: where the host's file is. Nothing that is missing or different is
    passed over: every problem is a sentence for a person."""
    result = []
    for entry, kind in ((e, k) for group, k in CARRIED.items() for e in data.get(group, ())):
        found, wrong = None, []
        name = entry["file"]
        if os.path.basename(name) != name or "\\" in name:
            wrong.append("%s: \"%s\" must be a file name without a folder." % (entry["name"], name))
        elif not os.path.isfile(os.path.join(folder, name)):
            wrong.append("%s: its file %s is not here." % (entry["name"], name))
        else:
            try:
                found = read(os.path.join(folder, name))
            except VehicleFileError as error:
                wrong.append("%s: %s" % (entry["name"], error))
        if found:
            if found.get("type") != kind:
                wrong.append("%s: %s does not describe %s." % (entry["name"], name, TYPE_NAMES[kind]))
            if found.get("id") != entry["id"]:
                wrong.append("%s: %s is for something else, \"%s\"."
                             % (entry["name"], name, found.get("id")))
            if found.get("revision") != entry["revision"]:
                wrong.append("%s: the vehicle was checked with revision %s of it, and %s has revision %s."
                             % (entry["name"], entry["revision"], name, found.get("revision")))
            mass = look_up(found, "size.mass_kg")
            if mass is not None and abs(mass - entry["mass_kg"]) > 0.01 * entry["mass_kg"]:
                wrong.append("%s: the vehicle counts %g kg for it, and its own file says %g kg."
                             % (entry["name"], entry["mass_kg"], mass))
            needs = look_up(found, "power.max_w")
            if needs is not None and needs > entry["power_max_w"]:
                wrong.append("%s: it needs up to %g W, and the vehicle gives it %g W."
                             % (entry["name"], needs, entry["power_max_w"]))
        result.append((entry, found, wrong))
    return result


# -- a new revision -------------------------------------------------------------
def corrected(data, name, value, label, person, reason, date):
    """A copy with one value set by a person, as the next revision."""
    data = copy.deepcopy(data)
    place = PLACES.get(name, name)
    put(data, place, value)
    data.setdefault("basis", {})[place] = {"label": label, "source": reason}
    data["revision"] += 1
    data.setdefault("changes", []).append(
        {"revision": data["revision"], "date": date, "by": person or "not given",
         "why": "%s: %s" % (place, reason)})
    return data


def filled(old, newer):
    """old with everything that it lacks and newer has. What old says stays."""
    if isinstance(old, dict) and isinstance(newer, dict):
        result = {k: filled(v, newer[k]) if k in newer else v for k, v in old.items()}
        return {**result, **{k: copy.deepcopy(v) for k, v in newer.items() if k not in old}}
    if isinstance(old, list) and isinstance(newer, list) and all(
            isinstance(e, dict) and "id" in e for e in old + newer):
        by_id, have = {e["id"]: e for e in newer}, {e["id"] for e in old}
        result = [filled(e, by_id.get(e["id"], {})) for e in old]
        result += [copy.deepcopy(e) for e in newer if e["id"] not in have]
        order = list(by_id)
        return sorted(result, key=lambda e: order.index(e["id"]) if e["id"] in by_id else len(order))
    return old
