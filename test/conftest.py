# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later
import json
import os
import sys

import numpy as np
import pytest
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "ltv_path_planner"))

from route import Area, Obstacle, Site, Terrain, Vehicle     # noqa: E402

X0, Y0 = -11302.5, -12222.5     # the lander


def at(x, y):
    """Map position of a place in the sim frame, as in docs/scene_layout.md."""
    return X0 - x, Y0 - y


@pytest.fixture(scope="session")
def vehicle():
    return Vehicle.load(os.path.join(ROOT, "vehicles", "ltv-sim-1.json"))


@pytest.fixture(scope="session")
def terrain():
    heights = np.array(Image.open(os.path.join(ROOT, "map/dem/site01_near_5m.tif")))
    return Terrain(heights, -11905.0, -11620.0, 5.0)


@pytest.fixture()
def site():
    """The Moon map, read as the plugin does."""
    with open(os.path.join(ROOT, "map/site_layout.geojson")) as f:
        features = json.load(f)["features"]
    result = Site(boundary=[])
    for feature in features:
        p, c = feature["properties"], feature["geometry"]["coordinates"]
        if p["name"] == "drivable_area":
            result.boundary = [tuple(q) for q in c[0][:-1]]
        elif p["name"].endswith("keepout_5m"):
            result.areas.append(Area(p["name"], "keep_out", c[0]))
        elif "radius_m" in p:
            result.obstacles.append(Obstacle(p["name"], *c, p["radius_m"], p["height_m"]))
    result.base = (X0, Y0, 6.6)
    return result
