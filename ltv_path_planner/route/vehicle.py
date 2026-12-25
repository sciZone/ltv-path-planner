# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later
"""The vehicle information file: what one LTV is and what it can do.

One JSON file per vehicle (vehicles/ in the repository, explained there), meant
for every program that needs to know the vehicle. vehicle_file.py reads both
formats; the names used here, such as "limits.max_tilt_deg", are the same for both.
"""

import copy
import datetime
import math

from . import vehicle_file
from .vehicle_file import MOON_GRAVITY, VehicleFileError

# name: (lowest, highest) allowed
NUMBERS = {
    "size.front_m": (0.1, 20), "size.rear_m": (0.1, 20), "size.width_m": (0.2, 20),
    "size.height_m": (0.1, 20), "size.wheelbase_m": (0.1, 20), "size.track_m": (0.1, 20),
    "size.ground_clearance_m": (0.01, 5),
    "limits.max_tilt_deg": (1, 45), "limits.lean_per_slope": (1, 2),
    "limits.dark_stay_min": (1, 10000), "limits.max_step_m": (0, 2),
    "limits.turn_slope_deg": (0, 45), "limits.clearance_m": (0, 10),
    "limits.boulder_height_m": (0, 10), "limits.boulder_clearance_m": (0, 10),
    "limits.overhead_clearance_m": (0, 10), "limits.min_battery_pct": (0, 95),
    "speeds.cruise_m_s": (0.01, 10), "speeds.careful_m_s": (0.01, 10),
    "speeds.reverse_m_s": (0.01, 10), "speeds.turn_deg_s": (0.5, 180),
    "power.battery_wh": (1, 1e6), "power.electronics_w": (0, 1e5),
    "power.rolling": (0, 2), "power.efficiency": (0.05, 1),
    "radio.range_m": (1, 1e6), "radio.antenna_height_m": (0, 50),
    "lane.widths": (1, 10),
    "position.best_error_m": (0, 10), "position.drift_pct": (0, 50),
}
# Newer than the first files, with what counts where a file does not have them
OPTIONAL = {"limits.lean_per_slope": 1.0, "limits.dark_stay_min": 240}
SWITCHES = ("moves.can_reverse", "moves.can_turn_in_place")


# How heavy it is: mass and the scrub per newton of weight, or in format 1 the weight on the Moon
WEIGHT = {2: {"power.mass_kg": (0.001, 1e6), "power.scrub_m": (0, 100)},
          1: {"power.weight_n": (1, 1e6), "power.scrub_n_m": (0, 1e6)}}


VehicleError = VehicleFileError


class Vehicle:
    def __init__(self, data):
        self.data = data
        if not isinstance(data, dict) or data.get("format") not in WEIGHT:
            raise VehicleError("This is not a vehicle file of format 1 or 2.")
        self.view = vehicle_file.driving_view(data)
        for key, kind in (("id", str), ("revision", int), ("name", str), ("items", list)):
            if not isinstance(data.get(key), kind):
                raise VehicleError("The vehicle file has no valid \"%s\"." % key)
        for name, (low, high) in {**NUMBERS, **WEIGHT[data["format"]]}.items():
            value = self.get(name)
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not low <= value <= high):
                raise VehicleError("%s must be a number from %g to %g." % (name, low, high))
        for name in SWITCHES:
            if not isinstance(self.get(name), bool):
                raise VehicleError("%s must be true or false." % name)
        self.id, self.revision, self.name = data["id"], data["revision"], data["name"]
        self.can_label = data["format"] == 2
        self.items = {i["id"]: i for i in data["items"]}
        for item in data["items"]:
            for action in item.get("actions", ()):
                if action.get("where") not in ("stop", "segment"):
                    raise VehicleError("%s: \"where\" must be stop or segment." % action.get("id"))
                if action["where"] == "segment" and "end_action" not in action:
                    raise VehicleError("%s needs an \"end_action\"." % action["id"])
        for item in data["items"]:
            for part in item.get("parts", ()):
                if part not in self.items or self.items[part].get("parts"):
                    raise VehicleError("%s: its part %s is not an item of its own." % (item["id"], part))
        self.half_width = self.get("size.width_m") / 2
        # It leans more than the ground slopes: its weight presses the lower wheels in
        self.max_slope = self.get("limits.max_tilt_deg") / self.get("limits.lean_per_slope")
        # Farthest corner from the centre, about which it turns in place
        self.turn_radius = math.hypot(max(self.get("size.front_m"), self.get("size.rear_m")),
                                      self.half_width)
        # The lane is this many vehicle widths across in total, so the vehicle
        # may stray this far to each side of its line.
        self.stray = self.half_width * (self.get("lane.widths") - 1)

    @classmethod
    def load(cls, path):
        return cls(vehicle_file.read(path))

    def get(self, name):
        value = vehicle_file.look_up(self.view, name)
        return OPTIONAL.get(name) if value is None else value

    def label(self, name):
        """How good a number is: measured, data sheet, estimated, guessed, or "" """
        place = name if self.data["format"] == 1 else vehicle_file.PLACES[name]
        return vehicle_file.basis(self.data, place) or ""

    def is_guess(self, name):
        return self.label(name) == "guessed"

    def changed(self, name, value, label="estimated", person="", reason="Corrected in the planner"):
        """A copy with one value set by a person, as the next revision."""
        if self.data["format"] == 1:
            data = copy.deepcopy(self.data)
            vehicle_file.put(data, name, value)
            data["guessed"] = [g for g in data.get("guessed", ()) if g != name]
            data["revision"] += 1
            return Vehicle(data)
        if label not in vehicle_file.LABELS:
            raise VehicleError("Choose one of these: %s." % ", ".join(vehicle_file.LABELS))
        return Vehicle(vehicle_file.corrected(self.data, name, value, label, person, reason,
                                              datetime.date.today().isoformat()))

    def corrections(self, newer):
        """{name: value} that a person set in this file of format 1, as seen by
        comparing it with the format 2 file that takes its place."""
        names = (*NUMBERS, *SWITCHES)
        return {n: self.get(n) for n in names if not self.is_guess(n)
                and (self.get(n) != newer.get(n) or newer.is_guess(n))}

    def with_new_items(self, newer):
        """This vehicle with all that a newer file has and this one lacks. The
        same vehicle if there is nothing. Corrected values stay."""
        if newer.id != self.id:
            return self
        if self.data["format"] == 1 and newer.data["format"] == 2:
            mine = self.corrections(newer)
            if not mine:
                return newer
            result = newer
            for name, value in mine.items():
                result = result.changed(name, value, reason="Corrected in the planner, format 1")
            data = result.data
        else:
            data = vehicle_file.filled(self.data, newer.data)
            if data == self.data:
                return self
        data["revision"] = max(self.revision, newer.revision) + 1
        return Vehicle(data)

    def supplies(self, item):
        """{id: watts} of what draws power when this item works. An item with
        parts, such as both side lights, is its parts and nothing more."""
        return {i: self.items[i].get("power_w", 0)
                for i in self.items[item].get("parts") or (item,)}

    def action(self, item, action):
        for a in self.items.get(item, {}).get("actions", ()):
            if a["id"] == action:
                return a
        return None

    def actions(self, where):
        """(item, action) for everything it can do at a "stop" or on a "segment"."""
        return [(i, a) for i in self.items.values() for a in i["actions"] if a["where"] == where]

    def weight(self, gravity):
        """(weight in N, effort of turning on the spot in N m)"""
        p = self.view["power"]
        if self.data["format"] == 1:        # for the Moon
            there = gravity / MOON_GRAVITY
            return p["weight_n"] * there, p["scrub_n_m"] * there
        weight = p["mass_kg"] * gravity
        return weight, p["scrub_m"] * weight

    def drive_power(self, speed, slope, gravity=MOON_GRAVITY):
        """Electrical watts to drive; slope in radians, positive uphill."""
        p = self.view["power"]
        push = self.weight(gravity)[0] * (p["rolling"] * math.cos(slope) + math.sin(slope))
        return max(0.0, push * speed) / p["efficiency"]

    def turn_power(self, gravity=MOON_GRAVITY):
        return (self.weight(gravity)[1] * math.radians(self.get("speeds.turn_deg_s"))
                / self.view["power"]["efficiency"])
