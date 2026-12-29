# LTV Path Planner

A panel in QGIS (3.34 or newer) for planning where a lunar terrain vehicle (LTV) drives
and what it does there. It finds safe routes over real lunar terrain and writes a plan
file. It never moves a vehicle.

By sci_Zone, Inc. Early version: the plan and vehicle file formats are drafts and may
change. **Don't rely on it for a real vehicle without checks of your own.**

## Install and start

1. Download `ltv_path_planner.zip` from the
   [releases](https://github.com/sciZone/ltv-path-planner/releases). Don't unpack it.
2. In QGIS: Plugins > Manage and Install Plugins > Install from ZIP.
3. Download this repository too (Code, then Download ZIP) and unpack it, for the sample map.
4. Open the sample map, `map/shackleton_ridge_site.qgs`, then Plugins > LTV Path Planner.

The plugin uses only what comes with QGIS. It works with the sample map only, so far.
To make the plugin's ZIP yourself, run `python3 make_zip.py`.

The [user guide](docs/SZ-MOBILITY-LTVUSERGUIDE-001_user_guide.pdf) has a first plan step by
step, every tab, and the methods and formulas.

**Protect your data.** Everything here is generic, for test and demonstration. Vehicle files,
maps, sites and plans of your own can hold proprietary data, or data restricted under EAR,
ITAR or CUI rules. Do your own export review before you use the planner with an actual
vehicle or site, and don't attach such data to an issue here.

## The tabs

| Tab | What for |
|-----|----------|
| Stops | Places to go, in order: clicked, from the map, or saved before. Any number of things to do at a stop or on the way to the next one. Back in, and which way the nose points. |
| Areas | Extra keep-out, limited-time and caution areas |
| Routes | Finds the primary route and up to two alternates, and says what to check. Where the position would be too uncertain, it can add stops to correct it, as many as the primary route needs, and remove them again. |
| Problems | What the LTV does for each kind of fault |
| Export | Writes the plan for the LTV |
| Vehicle | Size and limits from the [vehicle file](vehicles/README.md), each with how sure it is. Double-click to correct. "Get it from QS/Mobility" takes the vehicle's own copy. |

Drafts, saved points and corrected vehicle files are kept in `Documents/LTV plans`,
or in the home folder if a cloud service copies Documents. **Use another folder** on
the Export tab changes it, and the panel warns when the folder looks cloud-synced.
It goes by folder names, so it cannot see iCloud copying a Mac's own Documents.
The plugin sends nothing out. Only "Get it from QS/Mobility" uses a connection: it reads
the vehicle file from QS/Mobility, sci_Zone's vehicle console, on your own computer.

**Save** keeps the routes that were found with the plan. Any change to the stops,
work, areas, options, vehicle file or map can make a route wrong, so the panel then
drops the routes, says why, and asks for **Find routes** again. The same check runs
when a saved plan is opened.

## How a route is found

- The LTV turns in place, so a route is straight lines with turns between them.
  A line needs the vehicle's width and the clearance on each side. A turn needs
  its farthest corner to clear.
- Without room to turn at a stop, it drives in straight and leaves the same way
  in reverse. A vehicle that cannot reverse is kept out of any place where it
  could not turn.
- Slopes, tight places and caution areas cost extra. Alternates are pushed away
  from the routes already found, stop by stop. They pass by the stops that are only
  for a position fix and get fixes of their own, so that the LTV can leave the
  primary at one stop and join it again at another with a position as good as there.
- Position fixes are planned as if the position drifts a third faster than the vehicle
  file says, so that one wheel that spins does not stop the LTV.
- Every route that backs in to a stop corrects its position at the turning place just
  before it, because turning costs position. It needs a beacon or the like in reach there.
- The search uses a 0.5 m grid. Every route is then measured again with exact
  distances before it is shown.
- The lane is two vehicle widths by default, less in tight places, or what an
  instrument needs (`path_accuracy_m`).

**What it cannot see:** the elevation map has one height every 5 m, and only
objects in `map/site_layout.geojson` are known. Smaller rocks and holes are for
the LTV's own sensors.

**Not in it yet:** other maps, vehicles that cannot turn in place, and local position
beacons in the panel (`route.Beacon` is ready for them).

## The code

| Part | What |
|------|------|
| `ltv_path_planner/route/` | Route finding, checks and export. Python and numpy only, no QGIS. |
| `ltv_path_planner/*.py` | The panel, the drawing on the map, and reading the project |
| `vehicles/` | Vehicle files: one per vehicle, with how sure each number is |
| `plan_format/` | The plan format, a draft |
| `map/` | The sample map |
| `docs/` | The user guide |

    python3 -m pytest test     # needs numpy, pillow, pytest, jsonschema

## License

Copyright (c) 2026 sci_Zone, Inc.

This program is free software; you can redistribute it and/or modify it under the terms of
the GNU General Public License as published by the Free Software Foundation; either
version 2 of the License, or (at your option) any later version. It comes with ABSOLUTELY
NO WARRANTY. See [LICENSE](LICENSE).

The vehicle files, their schema (`vehicles/`) and `ltv_path_planner/route/vehicle_file.py`
may also be used under Apache 2.0 ([text](LICENSES/Apache-2.0.txt)), as you choose. The
elevation data comes from NASA: see [map/README.md](map/README.md). The user guide is under
CC BY 4.0 (creativecommons.org/licenses/by/4.0).

The license covers the code, not the names: sci_Zone and QS/Mobility stay sci_Zone's, and
sci_Zone releases the official versions.
