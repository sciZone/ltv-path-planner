# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later
"""The vehicle file in the planner: both formats, corrections, other types."""

import copy
import json
import math
import os

import pytest
from route import Vehicle, VehicleError

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
FORMAT_1 = os.path.join(HERE, "ltv-sim-1-format-1.json")


def test_format_1_still_opens_and_says_the_same(vehicle):
    old = Vehicle.load(FORMAT_1)
    for name in ("size.width_m", "size.track_m", "limits.max_tilt_deg", "limits.min_battery_pct",
                 "speeds.cruise_m_s", "power.battery_wh", "radio.range_m", "lane.widths",
                 "position.drift_pct", "moves.can_reverse"):
        assert old.get(name) == vehicle.get(name), name
        assert old.is_guess(name) == vehicle.is_guess(name), name
    # The mass is now that of the simulator's model, 1.4 % more
    for get in (lambda v: v.drive_power(0.5, 0.1), lambda v: v.turn_power()):
        assert get(vehicle) / get(old) == pytest.approx(861.7 / 850, rel=2e-3)


def test_weight_follows_the_gravity(vehicle):
    assert vehicle.drive_power(0.5, 0, 9.81) == pytest.approx(vehicle.drive_power(0.5, 0) * 9.81 / 1.62)
    old = Vehicle.load(FORMAT_1)
    assert old.turn_power(9.81) == pytest.approx(old.turn_power() * 9.81 / 1.62)


def test_a_correction_says_who_and_how_sure(vehicle):
    before = copy.deepcopy(vehicle.data)
    mine = vehicle.changed("limits.max_tilt_deg", 12, "measured", "Dana")
    assert vehicle.data == before
    assert mine.get("limits.max_tilt_deg") == 12 and mine.label("limits.max_tilt_deg") == "measured"
    assert mine.label("limits.turn_slope_deg") == "guessed"
    last = mine.data["changes"][-1]
    assert (last["revision"], last["by"]) == (mine.revision, "Dana") and "max_tilt" in last["why"]
    with pytest.raises(VehicleError, match="Choose one"):
        vehicle.changed("limits.max_tilt_deg", 12, "sure")


def test_corrections_in_format_1_move_to_format_2(vehicle):
    old = Vehicle.load(FORMAT_1)
    assert old.with_new_items(vehicle) is vehicle           # nothing was corrected
    # 0.3 m/s is what it was: confirmed, so no longer a guess
    mine = old.changed("limits.max_tilt_deg", 12).changed("speeds.careful_m_s", 0.3)
    now = mine.with_new_items(vehicle)
    assert now.data["format"] == 2 and now.revision > max(mine.revision, vehicle.revision)
    assert now.get("limits.max_tilt_deg") == 12 and now.label("limits.max_tilt_deg") == "estimated"
    assert not now.is_guess("speeds.careful_m_s") and now.is_guess("speeds.cruise_m_s")
    assert now.data["sensors"] == vehicle.data["sensors"]


def test_a_corrected_file_gets_what_is_new(vehicle):
    data = copy.deepcopy(vehicle.data)
    data["items"] = [i for i in data["items"] if i["id"] != "drill.1"]
    del data["surface"]["rock_stop_m"]
    mine = Vehicle(data).changed("limits.max_tilt_deg", 12)
    now = mine.with_new_items(vehicle)
    assert list(now.items) == list(vehicle.items) and now.get("limits.rock_stop_m") == 5
    assert now.get("limits.max_tilt_deg") == 12 and not now.is_guess("limits.max_tilt_deg")
    assert now.revision == mine.revision + 1 and now.with_new_items(vehicle) is now


def test_only_surface_vehicles_can_be_planned_for():
    with pytest.raises(VehicleError, match="is a satellite"):
        Vehicle.load(os.path.join(ROOT, "vehicles/cubesat-ref-3u.json"))
    with pytest.raises(VehicleError, match="format 1 or 2"):
        Vehicle.load(os.path.join(ROOT, "vehicles/vehicle_format_2.schema.json"))


def test_a_file_without_a_needed_value_is_refused(vehicle):
    data = json.loads(json.dumps(vehicle.data))
    del data["surface"]["max_tilt_deg"]
    with pytest.raises(VehicleError, match="max_tilt_deg"):
        Vehicle(data)
    assert math.isclose(vehicle.max_slope, 12.5)
