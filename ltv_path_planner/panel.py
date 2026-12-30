# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later
"""The Path Planner panel."""

import copy
import json
import os
import re

from qgis.core import Qgis, QgsApplication, QgsTask
from qgis.PyQt.QtCore import QDateTime, Qt, QUrl
from qgis.PyQt.QtGui import QBrush, QColor, QDesktopServices
from qgis.PyQt.QtWidgets import (QAbstractItemView, QCheckBox, QDateTimeEdit, QDialog,
                                 QDockWidget, QFileDialog, QFormLayout, QGridLayout, QGroupBox,
                                 QHBoxLayout, QHeaderView, QLabel, QLineEdit,
                                 QListWidget, QMenu, QMessageBox, QProgressBar, QPushButton,
                                 QScrollArea, QSpinBox, QTableWidget, QTableWidgetItem, QTabWidget,
                                 QVBoxLayout, QWidget)

from . import moon_map
from .dialogs import AREA_KINDS, AreaDialog, OperationDialog, choice, number
from .overlay import ROUTE_COLORS, ClickTool, PlanOverlay
from .route import (Area, Plan, PlanError, Site, Stop, Vehicle, VehicleError, add_fixes,
                    export, find_routes, make_primary, without_fixes)
from .route.plan import (FAULTS, RESPONSES, allowed_responses, check_faults, fingerprint, first_trip,
                         saved_routes, slug)
from .route.search import Cancelled

ARRIVE = {"auto": "Any way that fits", "forward": "Nose first", "back_in": "Back in"}
MAP_LIMIT = ("The map has one height every 5 m. Rocks and holes that are not on it cannot be "
             "checked here: the LTV's own sensors have to catch them.")
WIDTH = 450         # pixels, so that every tab fits without scrolling sideways
CLOUD_WARNING = ("%s copies this folder to the internet. To keep plans on this computer, use another "
                 "folder. Files already here stay here.")
PICKED = ("The planner adds fixes only to the path it finds first. To keep this one, add stops along it "
          "yourself, with Navigation: Correct the position, or press Find routes to start over.")
CHANGED = ("The plan changed after its routes were found, so they no longer fit. Press Find routes to "
           "get new ones.")
UTC = "yyyy-MM-ddTHH:mm:ssZ"

# What the Vehicle tab shows: name in the file, words, unit
VEHICLE_ROWS = (
    ("size.width_m", "Width", "m"), ("size.front_m", "Center to front", "m"),
    ("size.rear_m", "Center to rear", "m"), ("size.height_m", "Height", "m"),
    ("size.ground_clearance_m", "Clearance underneath", "m"),
    ("moves.can_reverse", "Can reverse", ""), ("moves.can_turn_in_place", "Can turn in place", ""),
    ("limits.max_tilt_deg", "Most it may lean", "°"),
    ("limits.lean_per_slope", "Lean for each degree of slope", "°"),
    ("limits.turn_slope_deg", "Steepest slope to turn in place", "°"),
    ("limits.max_step_m", "Tallest rock it drives over", "m"),
    ("limits.clearance_m", "Room to keep beside things", "m"),
    ("limits.boulder_height_m", "A rock is a boulder above", "m"),
    ("limits.boulder_clearance_m", "Room to keep beside boulders", "m"),
    ("limits.overhead_clearance_m", "Room to keep overhead", "m"),
    ("limits.min_battery_pct", "Lowest battery", "%"),
    ("limits.dark_stay_min", "Longest stay in the dark", "min"),
    ("speeds.cruise_m_s", "Usual speed", "m/s"),
    ("speeds.careful_m_s", "Speed in tight or steep places", "m/s"),
    ("speeds.reverse_m_s", "Speed in reverse", "m/s"), ("speeds.turn_deg_s", "Turning speed", "°/s"),
    ("lane.widths", "Lane, in vehicle widths", ""),
    ("position.best_error_m", "Position error after a fix", "m"),
    ("position.drift_pct", "Position drift, of distance", "%"),
    ("power.battery_wh", "Battery size", "Wh"),
    ("power.electronics_w", "Power for electronics", "W"),
    ("radio.range_m", "Local radio range", "m"),
    ("radio.antenna_height_m", "Antenna height", "m"),
)


def minutes(seconds):
    return "%d min" % round(seconds / 60) if seconds >= 60 else "%d s" % round(seconds)


def button(words, action, tip=""):
    b = QPushButton(words)
    b.clicked.connect(lambda *_: action())
    b.setToolTip(tip)
    return b


def text(words="", color=None):
    label = QLabel(words)
    label.setWordWrap(True)
    if color:
        label.setStyleSheet("color: %s" % color)
    return label


def row(*widgets):
    line = QHBoxLayout()
    for w in widgets:
        line.addWidget(w)
    return line


class RouteTask(QgsTask):
    """Finds the routes in the background, so that QGIS stays usable."""

    def __init__(self, done, with_fixes, *work):
        super().__init__("Finding LTV routes", QgsTask.Flag.CanCancel)
        self.done, self.with_fixes = done, with_fixes
        self.vehicle, self.site, self.terrain, self.stops, self.options = work
        self.routes, self.error = None, None

    def run(self):
        try:
            start = 0
            if self.with_fixes:
                start = 50
                self.stops = add_fixes(self.vehicle, self.site, self.terrain, self.stops, self.options,
                                       lambda percent: self.setProgress(percent / 2), self.isCanceled)
            self.routes = find_routes(
                self.vehicle, self.site, self.terrain, self.stops, self.options,
                lambda percent: self.setProgress(start + percent * (100 - start) / 100),
                self.isCanceled)
            return True
        except Cancelled:
            return False
        except PlanError as error:
            self.error = str(error)
        except Exception as error:      # a fault in the planner must not take QGIS down
            self.error = "The planner failed: %s: %s" % (type(error).__name__, error)
        return False

    def finished(self, ok):
        self.done(self)


class PlannerPanel(QDockWidget):
    def __init__(self, iface):
        super().__init__("LTV Path Planner", iface.mainWindow())
        self.setObjectName("LtvPathPlanner")
        self.iface, self.canvas = iface, iface.mapCanvas()
        self.plan, self.routes, self.task = Plan(), [], None
        self.site_notes = []
        self.found_for = ""         # fingerprint of what the routes were found for
        self.found_on = None        # the site and terrain they were found on
        self.why_none = ""          # why there are no routes to show
        self.vehicle, self.shown, self.filling = None, 0, False
        self.overlay = PlanOverlay(self.canvas)
        self.tool = ClickTool(self.canvas)
        self.tool.clicked.connect(self.map_clicked)
        self.tool.ended.connect(self.map_ended)
        self.canvas.mapToolSet.connect(self.tool_changed)
        self.canvas.extentsChanged.connect(self.overlay.refresh)
        self.mode, self.before = None, None

        self.name = QLineEdit()
        self.name.setMaxLength(40)
        self.name.setPlaceholderText("Name of the plan")
        self.name.textEdited.connect(lambda t: setattr(self.plan, "name", t))
        self.tabs = QTabWidget()
        self.tabs.setUsesScrollButtons(True)
        for title, build in (("Stops", self.stops_tab), ("Areas", self.areas_tab),
                             ("Routes", self.routes_tab), ("Problems", self.faults_tab),
                             ("Export", self.export_tab), ("Vehicle", self.vehicle_tab)):
            page = QWidget()
            build(QVBoxLayout(page))
            if title == "Stops":
                self.stop_page = page
            area = QScrollArea()
            area.setWidgetResizable(True)
            area.setFrameShape(QScrollArea.Shape.NoFrame)
            area.setWidget(page)
            self.tabs.addTab(area, title)
        self.status = text()
        body = QWidget()
        layout = QVBoxLayout(body)
        layout.addWidget(self.name)
        layout.addLayout(row(button("New", self.new_plan), button("Open", self.open_plan),
                             button("Save", self.save_plan)))
        layout.addWidget(self.tabs, 1)
        layout.addWidget(self.status)
        body.setMinimumWidth(WIDTH)
        self.setWidget(body)
        self.load_vehicle()
        self.fill()

    def close_down(self):
        if self.task:
            self.task.cancel()
        self.canvas.extentsChanged.disconnect(self.overlay.refresh)
        self.canvas.mapToolSet.disconnect(self.tool_changed)
        if self.canvas.mapTool() is self.tool:
            self.canvas.unsetMapTool(self.tool)
        self.canvas.scene().removeItem(self.overlay)

    # -- telling the person ----------------------------------------------------
    def say(self, words, bad=False):
        self.status.setText(words)
        self.status.setStyleSheet("color: #b42318" if bad else "")

    # -- the pages ---------------------------------------------------------------
    def stops_tab(self, page):
        self.add_button = button("Add on the map", lambda: self.pick("add"),
                                 "Click places on the map. Right click when done.")
        self.add_button.setCheckable(True)
        self.saved_button = QPushButton("Add a saved point")
        self.saved_menu = QMenu(self.saved_button)
        self.saved_menu.aboutToShow.connect(self.fill_saved)
        self.saved_button.setMenu(self.saved_menu)
        page.addLayout(row(self.add_button, self.saved_button))
        self.empty = QWidget()
        first = QVBoxLayout(self.empty)
        first.setContentsMargins(0, 0, 0, 0)
        first.addWidget(text("This plan has no stops yet. Add them above, or start from the crater "
                             "trip and change it. The line already on the map from the parking pad "
                             "to the drill site is an old drawing, not a plan."))
        first.addWidget(button("Start from the crater trip", self.crater_trip))
        page.addWidget(self.empty)
        self.stop_list = QListWidget()
        self.stop_list.setMinimumHeight(170)
        self.stop_list.setWordWrap(True)
        self.stop_list.currentRowChanged.connect(self.stop_chosen)
        page.addWidget(self.stop_list, 1)
        page.addLayout(row(button("Up", lambda: self.shift_stop(-1)),
                           button("Down", lambda: self.shift_stop(1)),
                           button("Remove", self.remove_stop)))

        self.stop_box = QGroupBox("This stop")
        form = QFormLayout(self.stop_box)
        self.stop_name = QLineEdit()
        self.stop_name.setMaxLength(40)
        self.stop_name.textEdited.connect(self.stop_edited)
        form.addRow("Name", self.stop_name)
        self.move_button = button("Move on the map", lambda: self.pick("move"))
        self.move_button.setCheckable(True)
        form.addRow(row(self.move_button, button("Save this point", self.keep_point,
                                                 "Keep it for other plans")))
        self.arrive = choice(ARRIVE)
        self.arrive.currentIndexChanged.connect(self.stop_edited)
        form.addRow("Arrive", self.arrive)
        self.has_heading = QCheckBox("Nose points to")
        self.has_heading.toggled.connect(self.stop_edited)
        self.heading = number(0, 0, 359, "°", 0, 15)
        self.heading.setWrapping(True)
        self.heading.setToolTip("0 is up the map, 90 is right")
        self.heading.valueChanged.connect(self.stop_edited)
        form.addRow(self.has_heading, self.heading)
        self.safe = QCheckBox("Safe place to come back to and wait")
        self.safe.toggled.connect(self.stop_edited)
        form.addRow(self.safe)
        self.work_list = QListWidget()
        self.work_list.setMaximumHeight(90)
        self.work_list.itemDoubleClicked.connect(lambda *_: self.edit_work())
        form.addRow(QLabel("Work at this stop"))
        form.addRow(self.work_list)
        form.addRow(row(button("Add", self.add_work), button("Edit", self.edit_work),
                        button("Remove", self.remove_work)))
        page.addWidget(self.stop_box)

        self.way_box = QGroupBox("On the way to the next stop")
        form = QFormLayout(self.way_box)
        self.way_list = QListWidget()
        self.way_list.setMaximumHeight(70)
        self.way_list.itemDoubleClicked.connect(lambda *_: self.edit_work("segment"))
        form.addRow(QLabel("Work while driving"))
        form.addRow(self.way_list)
        form.addRow(row(button("Add", lambda: self.add_work("segment")),
                        button("Edit", lambda: self.edit_work("segment")),
                        button("Remove", lambda: self.remove_work("segment"))))
        self.detour = number(0, 0, 50, "m", 1, 0.5)
        self.detour.setToolTip("How far the LTV may leave its lane to go around something")
        self.detour.valueChanged.connect(self.stop_edited)
        form.addRow("May leave its lane by", self.detour)
        page.addWidget(self.way_box)

    def areas_tab(self, page):
        page.addWidget(text("Keep-out zones, rocks and the edge of the drivable area come from the "
                            "map. Draw more here: click the corners, then right click."))
        self.area_buttons = {k: button(words, lambda k=k: self.pick(k))
                             for k, words in AREA_KINDS.items()}
        for b in self.area_buttons.values():
            b.setCheckable(True)
        page.addLayout(row(*self.area_buttons.values()))
        self.area_list = QListWidget()
        self.area_list.itemDoubleClicked.connect(lambda *_: self.edit_area())
        page.addWidget(self.area_list, 1)
        page.addLayout(row(button("Edit", self.edit_area), button("Remove", self.remove_area)))
        page.addWidget(text("Caution is for places like a field of rocks: the planner goes around "
                            "if it can, and slowly through if it cannot."))

    def routes_tab(self, page):
        form = QFormLayout()
        self.clearance = number(0.5, 0, 10, "m", 2, 0.1)
        self.clearance.valueChanged.connect(self.options_edited)
        form.addRow("Room to keep on each side", self.clearance)
        self.battery = number(100, 1, 100, "%", 0, 5)
        self.battery.valueChanged.connect(self.options_edited)
        form.addRow("Battery at the start", self.battery)
        self.alternates = QSpinBox()
        self.alternates.setRange(0, 2)
        self.alternates.valueChanged.connect(self.options_edited)
        form.addRow("Alternate routes", self.alternates)
        self.contact = QCheckBox("Stay in reach of the local radio")
        self.contact.toggled.connect(self.options_edited)
        form.addRow(self.contact)
        page.addLayout(form)
        self.find_button = button("Find routes", lambda: self.find())
        page.addWidget(self.find_button)
        self.progress = QProgressBar()
        self.progress.hide()
        page.addWidget(self.progress)
        self.no_routes = text()
        page.addWidget(self.no_routes)
        self.table = QTableWidget(0, 6)
        self.table.setHorizontalHeaderLabels(
            ["Route", "Length", "Time", "Battery\nat the end", "Tightest\ngap", "Steepest"])
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.table.verticalHeader().hide()
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        self.table.setMinimumHeight(150)
        self.table.itemSelectionChanged.connect(self.route_chosen)
        page.addWidget(self.table)
        self.primary_button = button("Use this one as the primary", self.use_as_primary)
        page.addWidget(self.primary_button)
        self.findings = text()
        self.findings.setTextFormat(Qt.TextFormat.RichText)
        page.addWidget(self.findings)
        self.fix_button = button("Add position fixes", self.add_fixes,
                                 "Adds the stops that the primary route needs, in place of fixes added "
                                 "before, and finds the routes again")
        self.unfix_button = button("Remove added fixes", self.remove_fixes,
                                   "Removes all stops named Position fix that do nothing else")
        page.addLayout(row(self.fix_button, self.unfix_button))
        page.addStretch(1)
        page.addWidget(text(MAP_LIMIT, "#667085"))

    def faults_tab(self, page):
        page.addWidget(text("What the LTV does by itself. A person's Stop always wins."))
        self.fault_boxes = {}
        for fault, title in FAULTS.items():
            box = QGroupBox(title)
            grid = QGridLayout(box)
            allowed = {r: RESPONSES[r] for r in allowed_responses(fault)}
            steps = []
            for k in range(1 if len(allowed) == 1 else 3):
                combo = choice({**({} if k == 0 else {"": "Nothing more"}), **allowed})
                combo.setSizeAdjustPolicy(combo.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
                combo.setMinimumContentsLength(16)
                wait = number(10, 1, 1440, "min", 0)
                wait.setPrefix("for ")
                combo.currentIndexChanged.connect(self.faults_edited)
                wait.valueChanged.connect(self.faults_edited)
                grid.addWidget(QLabel("First" if k == 0 else "Then"), k, 0)
                grid.addWidget(combo, k, 1)
                grid.addWidget(wait, k, 2)
                steps.append((combo, wait))
            grid.setColumnStretch(1, 1)
            if fault == "link_lost":
                self.link_after = QSpinBox()
                self.link_after.setRange(0, 3600)
                self.link_after.setSuffix(" s")
                self.link_after.valueChanged.connect(self.faults_edited)
                grid.addWidget(QLabel("Counts as lost after"), 3, 0, 1, 2)
                grid.addWidget(self.link_after, 3, 2)
            self.fault_boxes[fault] = steps
            page.addWidget(box)
        self.fault_wrong = text("", "#b42318")
        page.addWidget(self.fault_wrong)
        page.addStretch(1)

    def export_tab(self, page):
        form = QFormLayout()
        self.author = QLineEdit()
        self.author.setMaxLength(40)
        self.author.setPlaceholderText("Your name")
        self.author.textEdited.connect(self.author_edited)
        form.addRow("Planned by", self.author)
        self.window = {}
        for key, words in (("not_before", "Start no earlier than"), ("not_after", "Start no later than")):
            edit = QDateTimeEdit()
            edit.setTimeSpec(Qt.TimeSpec.UTC)
            edit.setDisplayFormat("yyyy-MM-dd HH:mm 'UTC'")
            edit.setCalendarPopup(True)
            edit.dateTimeChanged.connect(self.window_edited)
            self.window[key] = edit
            form.addRow(words, edit)
        self.revision = QSpinBox()
        self.revision.setRange(1, 99999)
        self.revision.valueChanged.connect(lambda v: setattr(self.plan, "revision", v))
        form.addRow("Revision", self.revision)
        page.addLayout(form)
        page.addWidget(button("Export the plan for the LTV", self.export_plan))
        page.addWidget(text("The file format is a draft. Nothing here moves the LTV.", "#667085"))
        self.folder_label = text("", "#667085")
        page.addWidget(self.folder_label)
        self.cloud_label = text("", "#b42318")
        page.addWidget(self.cloud_label)
        page.addLayout(row(button("Open the folder", self.show_folder),
                           button("Use another folder", self.change_folder)))
        page.addStretch(1)

    def vehicle_tab(self, page):
        self.vehicle_words = text()
        page.addWidget(self.vehicle_words)
        self.vehicle_table = QTableWidget(len(VEHICLE_ROWS), 3)
        self.vehicle_table.setHorizontalHeaderLabels(["", "Value", "How sure"])
        self.vehicle_table.verticalHeader().hide()
        head = self.vehicle_table.horizontalHeader()
        head.setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
        head.setSectionResizeMode(0, QHeaderView.ResizeMode.Stretch)
        self.vehicle_table.setMinimumHeight(400)
        self.vehicle_table.itemChanged.connect(self.vehicle_edited)
        page.addWidget(self.vehicle_table, 1)
        row = QHBoxLayout()
        row.addWidget(button("Get it from QS/Mobility", self.fetch_vehicle,
                             "The vehicle has the master copy. QS/Mobility must be running."))
        row.addWidget(button("Open a vehicle file…", self.open_vehicle))
        page.addLayout(row)

    # -- showing the plan ----------------------------------------------------------
    def fill(self):
        """Everything from the plan into the panel."""
        p = self.plan
        p.author = p.author or moon_map.author()
        self.filling = True
        self.name.setText(p.name)
        self.author.setText(p.author)
        self.revision.setValue(p.revision)
        for key, edit in self.window.items():
            when = QDateTime.fromString(getattr(p, key), UTC)
            when.setTimeSpec(Qt.TimeSpec.UTC)
            edit.setDateTime(when)
        usual = self.vehicle.get("limits.clearance_m") if self.vehicle else 0.5
        self.clearance.setValue(usual if p.options.clearance is None else p.options.clearance)
        self.battery.setValue(p.options.start_battery_pct)
        self.alternates.setValue(p.options.alternates)
        self.contact.setChecked(p.options.stay_in_contact)
        self.link_after.setValue(p.link_lost_after_s)
        for fault, steps in self.fault_boxes.items():
            chosen = p.faults.get(fault, [])
            for k, (combo, wait) in enumerate(steps):
                what, seconds = chosen[k] if k < len(chosen) else ("", 0)
                combo.setCurrentIndex(max(0, combo.findData(what)))
                wait.setValue(seconds / 60 or 10)
        self.show_place()
        self.filling = False
        self.fill_stops(0)
        self.fill_areas()
        self.fill_routes()
        self.faults_edited()

    def words(self, operation):
        action = self.vehicle and self.vehicle.action(operation.item, operation.action)
        if action is None:
            return "%s %s" % (operation.item, operation.action)
        return "%s: %s" % (self.vehicle.items[operation.item]["name"], action["name"].lower())

    def fill_stops(self, chosen=None):
        chosen = self.stop_list.currentRow() if chosen is None else chosen
        self.filling = True
        self.stop_list.clear()
        for k, s in enumerate(self.plan.stops):
            if re.fullmatch(r"Stop \d+", s.name):       # nobody named it: follow the order
                s.name = "Stop %d" % (k + 1)
            line = "%d  %s" % (k + 1, s.name)
            if s.arrive == "back_in":
                line += " (back in)"
            if s.operations:
                line += "\n     " + ", ".join(self.words(o) for o in s.operations)
            if s.on_the_way and k < len(self.plan.stops) - 1:
                line += "\n     On the way to %d: %s" % (k + 2, ", ".join(
                    self.words(o) for o in s.on_the_way))
            self.stop_list.addItem(line)
        self.empty.setVisible(not self.plan.stops)
        self.filling = False
        self.stop_list.setCurrentRow(min(chosen, len(self.plan.stops) - 1))
        self.stop_chosen(self.stop_list.currentRow())
        self.draw()

    def stop(self):
        k = self.stop_list.currentRow()
        return self.plan.stops[k] if 0 <= k < len(self.plan.stops) else None

    def stop_chosen(self, k):
        if self.filling:
            return
        s = self.stop()
        self.stop_box.setVisible(s is not None)
        self.way_box.setVisible(s is not None and k < len(self.plan.stops) - 1)
        self.overlay.selected = k
        self.overlay.refresh()
        if s is None:
            return
        self.filling = True
        self.stop_box.setTitle("Stop %d" % (k + 1))
        self.stop_name.setText(s.name)
        self.arrive.setCurrentIndex(self.arrive.findData(s.arrive))
        self.has_heading.setChecked(s.heading is not None)
        self.heading.setValue(s.heading or 0)
        self.heading.setEnabled(s.heading is not None)
        self.safe.setChecked(s.safe)
        self.work_list.clear()
        for o in s.operations:
            self.work_list.addItem("%s%s" % (self.words(o), " (%s)" % minutes(o.planned_s)
                                             if o.planned_s else ""))
        self.way_list.clear()
        for o in s.on_the_way:
            self.way_list.addItem(self.words(o))
        for work in (self.work_list, self.way_list):    # so that Edit and Remove have one to act on
            work.setCurrentRow(work.count() - 1)
        self.detour.setValue(s.detour)
        self.filling = False

    def fill_areas(self):
        self.area_list.clear()
        for a in self.plan.areas:
            more = {"keep_out": "", "time_limit": ", at most %d min" % (a.max_time_s / 60),
                    "caution": ", at most %.2f m/s" % a.max_speed}[a.kind]
            self.area_list.addItem("%s: %s%s" % (AREA_KINDS[a.kind], a.name, more))
        self.draw()

    def draw(self):
        self.overlay.stops, self.overlay.areas = self.plan.stops, self.plan.areas
        self.overlay.routes, self.overlay.shown = self.routes, self.shown
        self.overlay.half_width = self.vehicle.half_width if self.vehicle else 0
        self.overlay.refresh()

    # -- changing the plan -----------------------------------------------------------
    def changed(self):
        """Routes found before no longer fit the plan."""
        if self.task:
            self.task.cancel()
        if self.routes:
            self.no_routes_because(CHANGED)
            self.say("The plan changed. Find the routes again.")
        elif self.why_none != CHANGED:      # an older reason may no longer be true
            self.no_routes_because("")
        self.draw()

    def no_routes_because(self, words):
        self.routes, self.shown, self.why_none = [], 0, words
        self.fill_routes()

    def stop_edited(self, *_):
        s = self.stop()
        if self.filling or s is None:
            return
        old = (s.arrive, s.heading, s.detour)
        s.name = self.stop_name.text().strip() or "Stop"
        s.arrive, s.safe = self.arrive.currentData(), self.safe.isChecked()
        s.heading = self.heading.value() if self.has_heading.isChecked() else None
        s.detour = self.detour.value()
        self.heading.setEnabled(s.heading is not None)
        if old != (s.arrive, s.heading, s.detour):
            self.changed()
        k = self.stop_list.currentRow()
        lines = self.stop_list.item(k).text().split("\n")
        lines[0] = "%d  %s%s" % (k + 1, s.name, " (back in)" if s.arrive == "back_in" else "")
        self.stop_list.item(k).setText("\n".join(lines))
        self.faults_edited()
        self.overlay.refresh()

    def shift_stop(self, by):
        k = self.stop_list.currentRow()
        if self.stop() and 0 <= k + by < len(self.plan.stops):
            stops = self.plan.stops
            stops[k], stops[k + by] = stops[k + by], stops[k]
            self.changed()
            self.fill_stops(k + by)

    def remove_stop(self):
        if self.stop():
            del self.plan.stops[self.stop_list.currentRow()]
            self.changed()
            self.fill_stops()

    def add_stop(self, name, x, y):
        self.plan.stops.append(Stop(name, round(x, 2), round(y, 2)))
        self.changed()
        self.fill_stops(len(self.plan.stops) - 1)

    def crater_trip(self):
        """A first plan to change: drill at the drill site, and back in at the pad."""
        try:
            places = moon_map.read_site()[1]
            pad, drill = places["Parking pad"], places["Drill site"]
        except (PlanError, KeyError):
            self.say("Open the Moon map first: the parking pad and drill site are not here.", True)
            return
        self.plan.stops = first_trip(pad, drill, self.vehicle)
        if self.plan.name == Plan().name:
            self.plan.name = "Crater trip"
        self.changed()
        self.fill()
        self.say(("Three stops added, with drilling at the drill site. It waits for a person's go. "
                  if self.plan.stops[1].operations else "Three stops added. ") + "Next: the Routes tab, then Find routes.")

    def fill_saved(self):
        self.saved_menu.clear()
        try:
            places = moon_map.read_site()[1]
        except PlanError:
            places = {}
        points = moon_map.saved_points()
        for group in (places, points):
            for name, (x, y) in group.items():
                self.saved_menu.addAction(name).triggered.connect(
                    lambda _=False, n=name, x=x, y=y: self.add_stop(n, x, y))
            self.saved_menu.addSeparator()
        if not places and not points:
            self.saved_menu.addAction("None yet").setEnabled(False)

    def add_fixes(self):
        """The position fixes that the primary route needs, in place of those
        added before."""
        self.find(with_fixes=True)

    def remove_fixes(self):
        kept = without_fixes(self.plan.stops)
        if kept != self.plan.stops:
            self.plan.stops = kept
            self.changed()
            self.fill_stops(0)
            self.say("The added position fixes are gone. Find the routes again.")

    def keep_point(self):
        s = self.stop()
        if s:
            moon_map.save_point(s.name, s.x, s.y)
            self.say("Saved the point %s." % s.name)

    def ask_work(self, where, operation=None):
        if not self.vehicle:
            return None
        window = OperationDialog(self, self.vehicle, where, operation)
        return window.operation() if window.exec() == QDialog.DialogCode.Accepted else None

    def work(self, where):
        """The chosen stop's list of work, and which of it is chosen."""
        s = self.stop()
        if s is None:
            return [], -1
        return ((s.operations, self.work_list.currentRow()) if where == "stop"
                else (s.on_the_way, self.way_list.currentRow()))

    def add_work(self, where="stop"):
        new = self.stop() and self.ask_work(where)
        if new:
            self.work(where)[0].append(new)
            self.changed()
            self.fill_stops()

    def edit_work(self, where="stop"):
        work, k = self.work(where)
        if not 0 <= k < len(work):
            self.say("Choose the work in the list first.")
            return
        new = self.ask_work(where, work[k])
        if new:
            self.work(where)[0][k] = new
            self.changed()
            self.fill_stops()

    def remove_work(self, where="stop"):
        work, k = self.work(where)
        if not 0 <= k < len(work):
            self.say("Choose the work in the list first.")
            return
        del work[k]
        self.changed()
        self.fill_stops()

    def ask_area(self, area):
        usual = self.vehicle.get("speeds.reverse_m_s") if self.vehicle else 0.2
        stay = self.vehicle.get("limits.dark_stay_min") if self.vehicle else 240
        window = AreaDialog(self, area, usual, stay)
        return window.result_area() if window.exec() == QDialog.DialogCode.Accepted else None

    def edit_area(self):
        k = self.area_list.currentRow()
        new = self.ask_area(self.plan.areas[k]) if k >= 0 else None
        if new:
            self.plan.areas[k] = new
            self.changed()
            self.fill_areas()

    def remove_area(self):
        k = self.area_list.currentRow()
        if k >= 0:
            del self.plan.areas[k]
            self.changed()
            self.fill_areas()

    def options_edited(self, *_):
        if self.filling:
            return
        o = self.plan.options
        usual = self.vehicle.get("limits.clearance_m") if self.vehicle else None
        o.clearance = None if self.clearance.value() == usual else self.clearance.value()
        o.start_battery_pct = self.battery.value()
        o.alternates = self.alternates.value()
        o.stay_in_contact = self.contact.isChecked()
        self.changed()

    def faults_edited(self, *_):
        if self.filling:
            return
        for fault, steps in self.fault_boxes.items():
            chosen, ended = [], False
            for k, (combo, wait) in enumerate(steps):
                combo.setEnabled(not ended)
                what = combo.currentData()
                ended = ended or not what
                if not ended:
                    chosen.append([what, 0])
                following = (k + 1 < len(steps) and bool(steps[k + 1][0].currentData()))
                wait.setVisible(not ended and what == "hold" and following)
                if not ended and what == "hold" and following:
                    chosen[-1][1] = int(wait.value() * 60)
            self.plan.faults[fault] = chosen
        self.plan.link_lost_after_s = self.link_after.value()
        # Whether there is an alternate is known once routes are found
        routes = self.routes or [None, None]
        self.fault_wrong.setText("\n".join(check_faults(self.plan, routes)))

    def author_edited(self, name):
        self.plan.author = name
        moon_map.set_author(name.strip())       # for the next plan too

    def window_edited(self, *_):
        if not self.filling:
            for key, edit in self.window.items():
                setattr(self.plan, key, edit.dateTime().toUTC().toString(UTC))

    # -- clicking on the map -----------------------------------------------------------
    def pick(self, mode):
        if self.mode == mode:       # pressed again: done
            self.map_ended()
            return
        if mode == "move" and not self.stop():
            return self.show_mode()
        self.mode, self.overlay.sketch = mode, []
        if self.canvas.mapTool() is not self.tool:
            self.before = self.canvas.mapTool()
            self.canvas.setMapTool(self.tool)
        self.show_mode()
        self.say({"add": "Click on the map for each stop, in order. Right click when done.",
                  "move": "Click where stop %d should be." % (self.stop_list.currentRow() + 1)
                  }.get(mode, "Click the corners of the area. Right click when done."))

    def show_mode(self):
        self.add_button.setChecked(self.mode == "add")
        self.move_button.setChecked(self.mode == "move")
        for kind, b in self.area_buttons.items():
            b.setChecked(self.mode == kind)

    def map_clicked(self, x, y):
        if self.mode == "add":
            self.add_stop("Stop %d" % (len(self.plan.stops) + 1), x, y)
        elif self.mode == "move":
            s = self.stop()
            if s:
                s.x, s.y = round(x, 2), round(y, 2)
                self.changed()
            self.map_ended()
        elif self.mode:
            self.overlay.sketch.append((round(x, 2), round(y, 2)))
            self.overlay.refresh()

    def map_ended(self):
        mode, ring = self.mode, self.overlay.sketch
        self.leave_map()
        if mode in AREA_KINDS:
            if len(ring) < 3:
                self.say("An area needs at least three corners.", True)
                return
            count = sum(a.kind == mode for a in self.plan.areas) + 1
            new = self.ask_area(Area("%s %d" % (AREA_KINDS[mode], count), mode, ring))
            if new:
                self.plan.areas.append(new)
                self.changed()
                self.fill_areas()

    def leave_map(self):
        self.mode, self.overlay.sketch = None, []
        self.say("")
        self.show_mode()
        if self.canvas.mapTool() is self.tool:
            if self.before:
                self.canvas.setMapTool(self.before)
            else:
                self.canvas.unsetMapTool(self.tool)
        self.overlay.refresh()

    def tool_changed(self, new, old=None):
        if new is not self.tool and self.mode:      # the person took another map tool
            self.mode, self.overlay.sketch = None, []
            self.say("")
            self.show_mode()
            self.overlay.refresh()

    # -- the routes ------------------------------------------------------------------
    def site(self):
        """The map's site with the areas drawn here, and notes about it."""
        site, _, notes = moon_map.read_site()
        return Site(site.boundary, site.obstacles, site.areas + self.plan.areas, site.base,
                    site.beacons), notes

    def find(self, with_fixes=False):
        if self.task:
            self.task.cancel()
            return
        try:
            if self.vehicle is None:
                self.load_vehicle()
            if self.vehicle is None:
                return
            site, self.site_notes = self.site()
            terrain = moon_map.read_terrain()
        except PlanError as error:
            self.say(str(error), True)
            return
        self.no_routes_because("Finding routes...")
        self.found_for = fingerprint(self.plan, self.vehicle, site, terrain)
        self.found_on = (site, terrain)
        # The task gets copies: the person may go on editing
        plan = copy.deepcopy(self.plan)
        self.stop_page.setEnabled(not with_fixes)       # its stops are about to be replaced
        self.task = RouteTask(self.found, with_fixes, self.vehicle, copy.deepcopy(site), terrain, plan.stops,
                              plan.options)
        self.task.progressChanged.connect(lambda v: self.progress.setValue(int(v)))
        self.progress.setValue(0)
        self.progress.show()
        self.find_button.setText("Cancel")
        self.say("Placing position fixes and finding routes..." if with_fixes else "Finding routes...")
        QgsApplication.taskManager().addTask(self.task)

    def found(self, task):
        if task is not self.task:
            return
        self.task = None
        self.stop_page.setEnabled(True)
        self.progress.hide()
        self.find_button.setText("Find routes")
        if task.isCanceled():
            self.no_routes_because("Stopped before any routes were found. Press Find routes when the "
                                   "plan is ready.")
            self.say("Stopped. Find the routes again when the plan is ready.")
        elif task.error:
            self.no_routes_because("No routes: %s" % task.error)
            self.say(task.error, True)
        else:
            added = ""
            if task.with_fixes:
                added = "The plan now has %d stops. " % len(task.stops)
                self.plan.stops = task.stops
                self.found_for = fingerprint(self.plan, self.vehicle, *self.found_on)
                self.fill_stops(0)
            self.routes = task.routes
            self.say(added + "Found %s. Press Save at the top to keep %s with the plan." % (
                self.count(), "it" if len(self.routes) == 1 else "them"))
            self.fill_routes()
            self.faults_edited()

    def count(self):
        return "%d route%s" % (len(self.routes), "s" * (len(self.routes) != 1))

    def fill_routes(self):
        self.filling = True
        self.no_routes.setText(self.why_none or (
            "No routes yet. Press Find routes." if len(self.plan.stops) > 1
            else "No routes yet. Add at least two stops, then press Find routes."))
        self.no_routes.setVisible(not self.routes)
        self.table.setVisible(bool(self.routes))
        self.primary_button.setVisible(bool(self.routes))
        self.table.setRowCount(len(self.routes))
        for k, r in enumerate(self.routes):
            cells = [r.name, "%.0f m" % r.distance, minutes(r.duration), "%.0f %%" % r.battery_end,
                     "%.1f m" % r.tightest().gap, "%.0f°" % r.steepest()]
            for c, words in enumerate(cells):
                cell = QTableWidgetItem(words)
                if c == 0:
                    cell.setForeground(QBrush(QColor(ROUTE_COLORS[k % 3])))
                if c == 4:
                    cell.setToolTip("Beside %s" % r.tightest().closest.replace("_", " "))
                self.table.setItem(k, c, cell)
        self.filling = False
        if self.routes:
            self.table.selectRow(self.shown)
        self.route_chosen()

    def route_chosen(self):
        if self.filling:
            return
        rows = self.table.selectionModel().selectedRows()
        self.shown = rows[0].row() if rows and self.routes else 0
        self.primary_button.setEnabled(bool(self.routes) and self.shown > 0)
        primary = self.routes[0] if self.routes and self.shown == 0 else None
        self.fix_button.setVisible(bool(primary and primary.fixes and not primary.picked))
        self.unfix_button.setVisible(without_fixes(self.plan.stops) != self.plan.stops)
        lines = []
        if self.routes:
            route = self.routes[self.shown]
            tight = route.tightest()
            picked = [PICKED] if route.picked and route.fixes else []
            lines = ["Tightest beside %s." % tight.closest.replace("_", " ")]
            if any(p.fix and p.halt for p in route.points):
                lines.append("It corrects its position at the turning place before it backs in.")
            own = sum(p.fix and not p.halt for p in route.points)
            if own:
                lines.append("It has %d position fix%s of its own." % (own, "es" * (own > 1)))
            lines = (["<span style='color:#b42318'><b>Problem:</b> %s</span>" % w
                      for w in route.problems]
                     + ["<b>Check:</b> %s" % w for w in route.warnings + picked + self.site_notes] + lines)
        self.findings.setText("<br><br>".join(lines))
        self.draw()

    def use_as_primary(self):
        self.routes, stops = make_primary(self.vehicle, *self.found_on, self.plan.stops,
                                          self.plan.options, self.routes, self.shown)
        self.shown, gone = 0, len(self.plan.stops) - len(stops)
        if gone:
            self.plan.stops = stops
            self.found_for = fingerprint(self.plan, self.vehicle, *self.found_on)
            self.fill_stops(0)
            self.say("The %d added position fixes that this path does not pass are gone." % gone)
        self.fill_routes()
        self.faults_edited()

    # -- the vehicle -------------------------------------------------------------------
    def load_vehicle(self):
        try:
            self.vehicle, self.vehicle_path, added = moon_map.read_vehicle()
            if added:
                self.say("Your corrected vehicle file now has these too: %s. It is revision %d, and "
                         "your corrections are kept." % (", ".join(added), self.vehicle.revision))
        except (PlanError, VehicleError, OSError) as error:
            self.vehicle = None
            self.say(str(error), True)
        self.fill_vehicle()

    def fill_vehicle(self):
        self.filling = True
        v = self.vehicle
        if v:
            self.vehicle_words.setText(
                "%s, revision %d. Each number is measured, from a data sheet, estimated or guessed. "
                "Double-click a value or its label to correct it: a new revision is saved in your "
                "plans folder. QS/Mobility needs the same revision to drive your plans.\n%s" % (v.name, v.revision, self.vehicle_path))
            for k, (name, words, unit) in enumerate(VEHICLE_ROWS):
                value = v.get(name)
                shown = ("Yes" if value else "No") if isinstance(value, bool) else (
                    "%g %s" % (value, unit)).strip()
                cells = [words, shown, v.label(name)]
                for c, content in enumerate(cells):
                    cell = QTableWidgetItem(content)
                    if c == 0 or c == 2 and not v.can_label:
                        cell.setFlags(cell.flags() & ~Qt.ItemFlag.ItemIsEditable)
                    if cells[2] == "guessed":
                        cell.setBackground(QBrush(QColor("#fff3d6")))
                        cell.setForeground(QBrush(QColor("#101828")))
                    self.vehicle_table.setItem(k, c, cell)
            self.vehicle_table.resizeRowsToContents()
        self.filling = False

    def fetch_vehicle(self):
        try:
            self.take_vehicle(moon_map.fetch_vehicle(), "from QS/Mobility")
        except (VehicleError, OSError, ValueError) as error:
            self.say(str(error), True)

    def open_vehicle(self):
        path, _ = QFileDialog.getOpenFileName(self, "Open a vehicle file", moon_map.folder(),
                                              "Vehicle files (*.json)")
        if path:
            try:
                self.take_vehicle(Vehicle.load(path), "from the file")
            except (VehicleError, OSError) as error:
                self.say(str(error), True)

    def take_vehicle(self, new, where):
        """Use this vehicle file from now on. Asks before corrections are lost."""
        old = self.vehicle
        if old and new.id != old.id:
            raise VehicleError("That file is for \"%s\". This map is for \"%s\"." % (new.id, old.id))
        if old and old.revision >= new.revision and old.data != new.data:
            yes = QMessageBox.StandardButton.Yes
            if QMessageBox.question(self, "Vehicle file", "You have revision %d, and the one %s is revision %d. "
                                    "Replace yours? A copy of yours is kept beside it."
                                    % (old.revision, where, new.revision)) != yes:
                return
        moon_map.keep_vehicle(new)
        self.load_vehicle()
        self.say("The vehicle file %s is in use: revision %d." % (where, self.vehicle.revision))
        self.changed()

    def vehicle_edited(self, cell):
        if self.filling or cell.column() == 0:
            return
        name, words, unit = VEHICLE_ROWS[cell.row()]
        typed, label = cell.text().strip(), "estimated"
        try:
            if cell.column() == 2:
                value, label = self.vehicle.get(name), typed.lower()
            elif isinstance(self.vehicle.get(name), bool):
                if typed.lower() not in ("yes", "no"):
                    raise VehicleError("%s: type Yes or No." % words)
                value = typed.lower() == "yes"
            else:
                value = float(typed.removesuffix(unit).strip().replace(",", ".")
                              if unit else typed.replace(",", "."))
            new = self.vehicle.changed(name, value, label, self.plan.author)
            self.vehicle_path = moon_map.write_vehicle(new)
        except (ValueError, OSError) as error:
            self.say(str(error) if isinstance(error, (VehicleError, OSError))
                     else "%s: type a number." % words, True)
        else:
            self.vehicle = new
            self.say("%s changed. The vehicle file is now revision %d." % (words, new.revision))
            self.changed()
            if self.plan.options.clearance is None:
                self.filling = True         # follows the vehicle file
                self.clearance.setValue(new.get("limits.clearance_m"))
        self.fill_vehicle()

    # -- files -------------------------------------------------------------------------
    def sure(self, question):
        if not self.plan.stops and not self.plan.areas:
            return True
        yes = QMessageBox.StandardButton.Yes
        return QMessageBox.question(self, "Path Planner", question) == yes

    def new_plan(self):
        if self.sure("Start a new plan? Changes you have not saved are lost."):
            self.use_plan(Plan())

    def use_plan(self, plan):
        self.leave_map()
        if self.task:
            self.task.cancel()
        self.plan, self.routes, self.shown, self.why_none = plan, [], 0, ""
        self.fill()

    def open_plan(self):
        path, _ = QFileDialog.getOpenFileName(self, "Open a plan", moon_map.folder(),
                                              "Plans (*.ltvplan.json)")
        if path and self.sure("Open another plan? Changes you have not saved are lost."):
            try:
                plan = Plan.load(path)
                routes, found_for = saved_routes(path)
                self.use_plan(plan)
                self.say("Opened %s. %s" % (os.path.basename(path),
                                            self.bring_back(routes, found_for)))
            except PlanError as error:
                self.say(str(error), True)

    def bring_back(self, routes, found_for):
        """Shows the routes saved with a plan if they still fit. Says what happened."""
        if not routes:
            if self.plan.stops:
                self.no_routes_because("This plan was saved without routes. Press Find routes, then "
                                       "Save to keep them with it.")
            return self.why_none
        try:
            site, notes = self.site()
            terrain = moon_map.read_terrain()
            fits = self.vehicle and found_for == fingerprint(self.plan, self.vehicle, site, terrain)
        except PlanError as error:
            self.no_routes_because("The saved routes cannot be checked: %s" % error)
            return self.why_none
        if not fits:
            self.no_routes_because("The map, the vehicle file or the planner changed after this plan's "
                                   "routes were found. Press Find routes to get new ones.")
            return self.why_none
        self.routes, self.shown, self.found_for, self.site_notes = routes, 0, found_for, notes
        self.found_on = (site, terrain)
        self.fill_routes()
        self.faults_edited()
        return "Its %s still fit%s." % (self.count(), "s" * (len(routes) == 1))

    def save_plan(self):
        start = os.path.join(moon_map.folder(), slug(self.plan.name) + ".ltvplan.json")
        path, _ = QFileDialog.getSaveFileName(self, "Save the plan", start, "Plans (*.ltvplan.json)")
        if path and self.write(lambda: self.plan.save(path, self.routes, self.found_for), path):
            self.say(self.status.text() + (" Its %s are in it." % self.count() if len(self.routes) > 1
                                           else " Its route is in it." if self.routes
                                           else " It has no routes yet."))

    def write(self, action, path):
        try:
            action()
            cloud = moon_map.cloud_service(path)
            self.say("Saved %s.%s" % (path, " %s copies that folder to the internet. You can change "
                                      "the folder on the Export tab." % cloud if cloud else ""))
            return True
        except OSError as error:
            self.say("Cannot save: %s" % error, True)
            return False

    def export_plan(self):
        if not self.routes:
            self.say("Find the routes first, on the Routes tab.", True)
            return
        try:
            data, notes = export(self.plan, self.routes, self.vehicle, self.site()[0])
        except PlanError as error:
            self.say(str(error), True)
            return
        name = "%s_r%d.geojson" % (slug(self.plan.name), self.plan.revision)
        path, _ = QFileDialog.getSaveFileName(self, "Export the plan",
                                              os.path.join(moon_map.folder(), name),
                                              "Plan for the LTV (*.geojson)")

        def put():
            with open(path, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=1)

        if path and self.write(put, path):
            self.say(" ".join([self.status.text().replace("Saved", "Exported", 1)] + notes))
            self.iface.messageBar().pushMessage("Path Planner", "Plan exported",
                                                Qgis.MessageLevel.Success, 5)

    def show_folder(self):
        QDesktopServices.openUrl(QUrl.fromLocalFile(moon_map.folder()))

    def show_place(self):
        path = moon_map.folder()
        cloud = moon_map.cloud_service(path)
        self.folder_label.setText("Plans, saved points and vehicle files are kept in %s" % path)
        self.cloud_label.setText(CLOUD_WARNING % cloud if cloud else "")
        self.cloud_label.setVisible(bool(cloud))

    def change_folder(self):
        path = QFileDialog.getExistingDirectory(self, "Folder for plans", moon_map.folder())
        if path:
            moon_map.set_folder(path)
            self.load_vehicle()
            self.show_place()
