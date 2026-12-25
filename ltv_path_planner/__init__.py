# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later
"""LTV Path Planner: a QGIS panel for planning rover drives.

The route finding is in route/ and does not need QGIS.
"""


def classFactory(iface):
    from .plugin import PathPlannerPlugin
    return PathPlannerPlugin(iface)
