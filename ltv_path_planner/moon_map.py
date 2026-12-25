# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later
"""What the planner reads from the open QGIS project, and where it keeps files."""

import contextlib
import json
import os
import urllib.request

import numpy as np
from qgis.core import Qgis, QgsProject, QgsRasterLayer, QgsVectorLayer, QgsWkbTypes
from qgis.PyQt.QtCore import QSettings, QStandardPaths

from .route import Area, Obstacle, PlanError, Site, Terrain, Vehicle, VehicleError

HERE = os.path.dirname(os.path.abspath(__file__))
FOLDER_KEY, AUTHOR_KEY = "ltv_path_planner/folder", "ltv_path_planner/author"
ADDRESS_KEY = "ltv_path_planner/qs_mobility"
CLOUDS = {"onedrive": "OneDrive", "iclouddrive": "iCloud", "mobile documents": "iCloud",
          "com~apple~clouddocs": "iCloud", "dropbox": "Dropbox", "google drive": "Google Drive",
          "googledrive": "Google Drive", "my drive": "Google Drive", "box sync": "Box"}
UNKNOWN_SIZE = (2.0, 2.0)       # m, radius and height for an object without a size
BASE_HEIGHT = 6.6               # m, the lander's antenna


def folder():
    """The folder for plans, saved points and corrected vehicle files: the one
    the person chose, else Documents, else (when a cloud service copies
    Documents) the home folder. Files already in Documents stay in use."""
    path = QSettings().value(FOLDER_KEY)
    if not path:
        path, home = (os.path.join(QStandardPaths.writableLocation(place), "LTV plans") for place in (
            QStandardPaths.StandardLocation.DocumentsLocation,
            QStandardPaths.StandardLocation.HomeLocation))
        if cloud_service(path) and not os.path.isdir(path):
            path = home
    os.makedirs(path, exist_ok=True)
    return path


def cloud_service(path):
    """The name of the service that copies this folder to the internet, or None.
    Known from the folder names those services use, so it can miss one."""
    for part in os.path.normpath(path).replace("\\", "/").lower().split("/"):
        for start, name in CLOUDS.items():
            if part.startswith(start):
                return name
    return None


def set_folder(path):
    QSettings().setValue(FOLDER_KEY, path)


def author():
    """Who planned last on this computer."""
    return QSettings().value(AUTHOR_KEY, "") or ""


def set_author(name):
    QSettings().setValue(AUTHOR_KEY, name)


def _layer(kind, ending, what):
    for layer in QgsProject.instance().mapLayers().values():
        if isinstance(layer, kind) and layer.source().split("|")[0].endswith(ending):
            return layer
    raise PlanError("Open the Moon map first: this project has no %s (%s)." % (what, ending))


def _known_sizes():
    """Sizes that came with the plugin, for a map made before it had them."""
    try:
        with open(os.path.join(HERE, "data", "site_layout.geojson"), encoding="utf-8") as f:
            return {p["name"]: (p["radius_m"], p["height_m"])
                    for p in (g["properties"] for g in json.load(f)["features"])
                    if "radius_m" in p}
    except OSError:
        return {}


def read_site():
    """(Site, named places on the map, notes) from the open project."""
    layer = _layer(QgsVectorLayer, "site_layout.geojson", "site layout")
    names = layer.fields().names()
    known, notes = _known_sizes(), []
    site, places = Site(boundary=[]), {}
    for feature in layer.getFeatures():
        name, shape = feature["name"], feature.geometry()
        kind = QgsWkbTypes.geometryType(shape.wkbType())
        if kind == QgsWkbTypes.GeometryType.PolygonGeometry:
            ring = [(p.x(), p.y()) for p in shape.asPolygon()[0]]
            if name == "drivable_area":
                site.boundary = ring[:-1]
            elif "keepout" in name:
                site.areas.append(Area(name, "keep_out", ring))
        elif kind == QgsWkbTypes.GeometryType.PointGeometry:
            p = shape.asPoint()
            if name in ("ltv", "parking_pad", "drill_site"):
                if name != "ltv":
                    places[name.replace("_", " ").capitalize()] = (p.x(), p.y())
                continue
            size = [feature[n] if n in names else None for n in ("radius_m", "height_m")]
            if not all(isinstance(v, (int, float)) for v in size):
                size = known.get(name)
            if size is None:
                size = UNKNOWN_SIZE
                notes.append("%s has no size on the map, so it is taken as %.0f m around."
                             % (name, 2 * UNKNOWN_SIZE[0]))
            site.obstacles.append(Obstacle(name, p.x(), p.y(), *size))
            if name == "lander":
                site.base = (p.x(), p.y(), BASE_HEIGHT)
    if not site.boundary:
        raise PlanError("The site layout has no drivable_area.")
    return site, places, notes


def read_terrain():
    layer = _layer(QgsRasterLayer, "site01_near_5m.tif", "elevation map")
    box, w, h = layer.extent(), layer.width(), layer.height()
    provider = layer.dataProvider()
    block = provider.block(1, box, w, h)
    if not block.isValid() or block.dataType() != Qgis.DataType.Float32:
        raise PlanError("The elevation map cannot be read.")
    z = np.frombuffer(bytes(block.data()), np.float32).reshape(h, w).astype(float)
    if provider.sourceHasNoDataValue(1):
        z[z == provider.sourceNoDataValue(1)] = np.nan
    return Terrain(z, box.xMinimum(), box.yMaximum(), box.width() / w)


# -- the vehicle ---------------------------------------------------------------
def corrected_path(vehicle_id):
    return os.path.join(folder(), "%s.vehicle.json" % vehicle_id)


def read_vehicle(vehicle_id="ltv-sim-1"):
    """(vehicle, its file, names of items just added). The newer of the file
    beside the map and the one that came with the plugin, or the person's
    corrected file. That one gets the items it does not have yet."""
    home = QgsProject.instance().homePath()
    given = [(Vehicle.load(path), os.path.normpath(path))
             for path in (os.path.join(home, "..", "vehicles", vehicle_id + ".json"),
                          os.path.join(HERE, "data", vehicle_id + ".json")) if os.path.isfile(path)]
    newest = max(given, key=lambda g: g[0].revision, default=None)
    path = corrected_path(vehicle_id)
    if os.path.isfile(path):
        old = Vehicle.load(path)
        vehicle = old.with_new_items(newest[0]) if newest else old
        added = [i["name"] for k, i in vehicle.items.items() if k not in old.items]
        if vehicle is not old:
            added = added or ["new limits"]
            with contextlib.suppress(OSError):      # still good for this session
                write_vehicle(vehicle)
        return vehicle, os.path.normpath(path), added
    if newest is None:
        raise PlanError("There is no vehicle file for %s." % vehicle_id)
    return (*newest, [])


def write_vehicle(vehicle):
    path = corrected_path(vehicle.id)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(vehicle.data, f, indent=1, ensure_ascii=False)
    return path


def keep_vehicle(vehicle):
    """Take this file in place of the corrected one, which stays as a copy."""
    path = corrected_path(vehicle.id)
    if os.path.isfile(path):
        os.replace(path, path[:-5] + ".before.json")
    write_vehicle(vehicle)


def fetch_vehicle():
    """The master copy, from QS/Mobility. The address can be changed in QGIS's
    settings (advanced), under the name in ADDRESS_KEY."""
    address = (QSettings().value(ADDRESS_KEY) or "http://localhost:8090").rstrip("/")
    if not address.lower().startswith(("http://", "https://")):
        raise VehicleError("The address of QS/Mobility must start with http:// or https://.")
    try:
        # Only http and https get here
        with urllib.request.urlopen(address + "/vehicle/file", timeout=4) as answer:  # nosec B310
            data = json.loads(answer.read(1_000_000))
    except (OSError, ValueError) as error:
        raise VehicleError("QS/Mobility did not give its vehicle file (%s). Start it, or save a copy "
                           "there and open that here." % error) from error
    return Vehicle(data)


# -- points to use again -------------------------------------------------------
def _points_path():
    return os.path.join(folder(), "saved_points.json")


def saved_points():
    try:
        with open(_points_path(), encoding="utf-8") as f:
            return {str(k): (float(v[0]), float(v[1])) for k, v in json.load(f).items()}
    except (OSError, ValueError, TypeError, IndexError, AttributeError):
        return {}


def save_point(name, x, y):
    points = saved_points()
    points[name] = (round(x, 2), round(y, 2))
    with open(_points_path(), "w", encoding="utf-8") as f:
        json.dump(points, f, indent=1)
