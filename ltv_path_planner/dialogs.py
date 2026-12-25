# SPDX-FileCopyrightText: 2026 sci_Zone, Inc.
# SPDX-License-Identifier: GPL-2.0-or-later
"""Small windows for one operation and for one area."""

from qgis.PyQt.QtWidgets import (QCheckBox, QComboBox, QDialog, QDialogButtonBox, QDoubleSpinBox,
                                 QFormLayout, QLabel, QLineEdit)

from .route import Area, Operation
from .route.plan import RESPONSES

IF_FAILS = {"continue": "Carry on", "skip": "Skip it", **{
    k: RESPONSES[k] for k in ("hold", "take_alternate", "go_to_safe_point", "return_home")}}
AREA_KINDS = {"keep_out": "Keep out", "time_limit": "Limited time", "caution": "Caution"}


def number(value, low, high, unit="", decimals=1, step=None):
    box = QDoubleSpinBox()
    box.setDecimals(decimals)
    box.setRange(low, high)
    box.setSingleStep(step or 10 ** -decimals)
    box.setValue(value)
    if unit:
        box.setSuffix(" " + unit)
    return box


def choice(options, current=None):
    """A drop-down of {value: words}."""
    box = QComboBox()
    for value, words in options.items():
        box.addItem(words, value)
    if current is not None:
        box.setCurrentIndex(max(0, box.findData(current)))
    return box


class _Window(QDialog):
    def __init__(self, parent, title):
        super().__init__(parent)
        self.setWindowTitle(title)
        self.form = QFormLayout(self)

    def finish(self):
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok
                                   | QDialogButtonBox.StandardButton.Cancel)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        self.form.addRow(buttons)


class OperationDialog(_Window):
    """One thing to do: at a stop, or on the way to the next one."""

    def __init__(self, parent, vehicle, where, operation=None):
        super().__init__(parent, "Work at this stop" if where == "stop"
                         else "Work on the way to the next stop")
        self.where = where
        self.actions = vehicle.actions(where)
        self.what = QComboBox()
        for item, action in self.actions:
            self.what.addItem("%s: %s" % (item["name"], action["name"]))
        self.form.addRow("What", self.what)
        self.note = QLabel()
        self.note.setWordWrap(True)
        self.form.addRow(self.note)
        self.minutes = number(0, 0, 1440, "min", 1)
        if where == "stop":
            self.form.addRow("Planned time", self.minutes)
        self.needs_go = QCheckBox("Wait for a person's go first")
        self.form.addRow(self.needs_go)
        self.if_fails = choice({k: v for k, v in IF_FAILS.items()
                                if where == "stop" or k != "continue"}, "hold")
        self.form.addRow("If it fails", self.if_fails)
        self.first_value_row = self.form.rowCount()
        self.values = {}
        self.finish()
        if operation:
            for k, (item, action) in enumerate(self.actions):
                if (item["id"], action["id"]) == (operation.item, operation.action):
                    self.what.setCurrentIndex(k)
        self.fill()
        if operation:
            self.minutes.setValue(operation.planned_s / 60)
            self.needs_go.setChecked(operation.needs_go)
            self.if_fails.setCurrentIndex(max(0, self.if_fails.findData(operation.if_fails)))
            for key, value in operation.values.items():
                if key in self.values:
                    self.values[key].setValue(value)
        self.what.currentIndexChanged.connect(self.fill)

    def fill(self):
        """The usual settings for the chosen action."""
        item, action = self.actions[self.what.currentIndex()]
        for box in self.values.values():
            self.form.removeRow(box)
        self.values = {}
        for k, v in enumerate(action.get("values", ())):
            box = number(v["default"], v["min"], v["max"], v.get("unit", ""), 2)
            self.values[v["id"]] = box
            self.form.insertRow(self.first_value_row + k, v["name"], box)
        self.minutes.setValue(action.get("planned_s", 0) / 60)
        self.needs_go.setChecked(action.get("needs_go", False))
        notes = []
        if action.get("straight"):
            notes.append("The LTV drives this part in one straight line.")
        if "path_accuracy_m" in action:
            notes.append("It has to stay within %.2f m of its line." % action["path_accuracy_m"])
        if item.get("planned_only"):
            notes.append("The simulator cannot do this yet. It can be planned.")
        self.note.setText(" ".join(notes))
        self.note.setVisible(bool(notes))

    def operation(self):
        item, action = self.actions[self.what.currentIndex()]
        return Operation(item["id"], action["id"],
                         {k: round(b.value(), 3) for k, b in self.values.items()},
                         round(self.minutes.value() * 60) if self.where == "stop" else 0,
                         self.needs_go.isChecked(), self.if_fails.currentData())


class AreaDialog(_Window):
    def __init__(self, parent, area, usual_speed, usual_stay):
        super().__init__(parent, AREA_KINDS[area.kind] + " area")
        self.area = area
        self.name = QLineEdit(area.name)
        self.name.setMaxLength(40)
        self.form.addRow("Name", self.name)
        self.minutes = number(area.max_time_s / 60 or usual_stay, 1, 10000, "min", 0)
        self.speed = number(area.max_speed or usual_speed, 0.05, 10, "m/s", 2, 0.05)
        self.needs_go = QCheckBox("Wait for a person's go before entering")
        self.needs_go.setChecked(area.needs_go)
        if area.kind == "time_limit":
            self.form.addRow("Longest stay", self.minutes)
        if area.kind == "caution":
            self.form.addRow("Top speed inside", self.speed)
            self.form.addRow(self.needs_go)
        self.finish()

    def result_area(self):
        a = Area(self.name.text().strip() or AREA_KINDS[self.area.kind], self.area.kind,
                 self.area.ring)
        if a.kind == "time_limit":
            a.max_time_s = self.minutes.value() * 60
        if a.kind == "caution":
            a.max_speed, a.needs_go = round(self.speed.value(), 3), self.needs_go.isChecked()
        return a
