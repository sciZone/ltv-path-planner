#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later
"""Pack the plugin for QGIS's "Install from ZIP".

  python3 make_zip.py [OUT.zip]

Adds the vehicle files and the site layout, for a map made before they existed.
"""

import os
import sys
import zipfile

ROOT = HERE = os.path.dirname(os.path.abspath(__file__))
NAME = "ltv_path_planner"


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, NAME + ".zip")
    with zipfile.ZipFile(out, "w", zipfile.ZIP_DEFLATED) as z:
        for folder, _, files in os.walk(os.path.join(HERE, NAME)):
            for f in sorted(files):
                if not f.endswith(".pyc"):
                    path = os.path.join(folder, f)
                    z.write(path, os.path.relpath(path, HERE))
        for f in sorted(os.listdir(os.path.join(ROOT, "vehicles"))):
            z.write(os.path.join(ROOT, "vehicles", f), "%s/data/%s" % (NAME, f))
        z.write(os.path.join(ROOT, "map/site_layout.geojson"), NAME + "/data/site_layout.geojson")
        z.write(os.path.join(ROOT, "README.md"), NAME + "/README.md")
        z.write(os.path.join(ROOT, "LICENSES/Apache-2.0.txt"), NAME + "/LICENSES/Apache-2.0.txt")
    print(out)


if __name__ == "__main__":
    main()
