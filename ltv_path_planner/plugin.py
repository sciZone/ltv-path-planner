# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later
"""Puts the Path Planner into QGIS: a button, a menu entry and the panel."""

import os

from qgis.PyQt.QtCore import Qt
from qgis.PyQt.QtGui import QIcon
from qgis.PyQt.QtWidgets import QAction

from .panel import PlannerPanel

HERE = os.path.dirname(os.path.abspath(__file__))
MENU = "LTV Path Planner"


class PathPlannerPlugin:
    def __init__(self, iface):
        self.iface = iface
        self.panel = self.action = None

    def initGui(self):
        self.action = QAction(QIcon(os.path.join(HERE, "icon.svg")), MENU, self.iface.mainWindow())
        self.action.setCheckable(True)
        self.action.toggled.connect(self.show)
        self.iface.addToolBarIcon(self.action)
        self.iface.addPluginToMenu(MENU, self.action)

    def show(self, on):
        if self.panel is None:
            if not on:
                return
            self.panel = PlannerPanel(self.iface)
            self.iface.addDockWidget(Qt.DockWidgetArea.RightDockWidgetArea, self.panel)
            self.panel.visibilityChanged.connect(self.shown)
        self.panel.setVisible(on)

    def shown(self, visible):
        # A panel behind another tab is not visible, but it is not closed either
        self.action.setChecked(visible or not self.panel.isHidden())
        self.panel.overlay.setVisible(not self.panel.isHidden())

    def unload(self):
        self.iface.removeToolBarIcon(self.action)
        self.iface.removePluginMenu(MENU, self.action)
        if self.panel:
            self.panel.close_down()
            self.iface.removeDockWidget(self.panel)
            self.panel.deleteLater()
            self.panel = None
