#!/usr/bin/env python3
"""
SCXML State Machine Editor
==========================

Graphical editor for SCXML state machines meant to drive a Drake LeafSystem.

    python scxml_editor.py [machine.scxml]

Requires PySide6 (pip install PySide6).

Workflow
--------
* Left panel  - define Inputs, Outputs and Variables (name, type, size, default).
* Canvas      - right-click / "Add state" (shortcut A) to add a state.
                Double-click a state to rename it.
                Drag from the purple dot on a state's header (or Shift+drag the
                state) onto another state to create a transition.
                Double-click a transition to edit its condition.
                Mouse wheel = zoom, right-drag = pan, Delete = remove selection.
* Right panel - inspector: what each state sets its outputs / variables to on entry.
* Live view   - Ctrl+L (or `--live [values.json]`): follows a running simulation
                through the snapshots DrakeMap's drake_probe.run_debug() writes to
                ~/.cache/drake_diagram_viewer/*.values.json.  The active state of the
                ScxmlStateMachine system glows yellow (other states are dimmed), the last transition taken is
                orange, and the live input/output values are listed in the Live panel.

File format
-----------
Standard SCXML plus a small extension namespace (dk:) that stores types,
default values and layout so files round-trip losslessly:

  <data id="..." expr="python literal" dk:kind="input|output|variable"
        dk:type="..." dk:size="n" dk:default="json"/>
  <state id="..." dk:x="" dk:y="">
    <onentry><assign location="out" expr="python expr" dk:mode="const|expr"
                     dk:value="json"/></onentry>
    <transition target="..." cond="python expr" event="..."> <assign .../> </transition>
  </state>

Transitions are written in priority order (first match wins).  The `expr`
attributes are valid Python (numpy as `np`, pydrake RigidTransform /
RotationMatrix / RollPitchYaw), so a runtime can eval them in a restricted
namespace.  For dk:mode="const" the JSON in dk:value is authoritative.
Built-in names usable in expressions: t, time_in_state, context_time
(context_time = context.get_time() in Drake; shown as a locked row in the
Variables table, never written to the datamodel).
"""

from __future__ import annotations

import argparse
import ast
import copy
import json
import keyword
import math
import os
import time
import re
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

from PySide6 import QtCore, QtGui, QtWidgets
from PySide6.QtCore import QPointF, QRectF, Qt


# =============================================================================
# Theme (Dracula)
# =============================================================================
class C:
    BG = "#282a36"
    BG_LIGHT = "#2f3141"
    BG_DARK = "#21222c"
    BG_DARKER = "#191a21"
    LINE = "#44475a"
    FG = "#f8f8f2"
    COMMENT = "#6272a4"
    CYAN = "#8be9fd"
    GREEN = "#50fa7b"
    ORANGE = "#ffb86c"
    PINK = "#ff79c6"
    PURPLE = "#bd93f9"
    RED = "#ff5555"
    YELLOW = "#f1fa8c"


KIND_COLOR = {"input": C.CYAN, "output": C.GREEN, "variable": C.ORANGE}

QSS = f"""
QWidget {{ background: {C.BG}; color: {C.FG}; font-size: 10pt; }}
QLabel, QCheckBox {{ background: transparent; }}
QLabel#heading {{ color: {C.PURPLE}; font-weight: bold; font-size: 9pt; letter-spacing: 1px; }}
QLabel#muted {{ color: {C.COMMENT}; }}
QLabel#codebox {{ background: {C.BG_DARK}; border: 1px solid {C.LINE}; border-radius: 4px; padding: 6px; }}
QMainWindow::separator {{ background: {C.BG_DARKER}; width: 3px; height: 3px; }}
QDockWidget {{ color: {C.PURPLE}; font-weight: bold; }}
QDockWidget::title {{ background: {C.BG_DARKER}; padding: 7px 10px; text-align: left; }}
QToolBar {{ background: {C.BG_DARKER}; border: none; spacing: 2px; padding: 4px 6px; }}
QToolBar::separator {{ background: {C.LINE}; width: 1px; margin: 4px 6px; }}
QToolButton {{ background: transparent; border: 1px solid transparent; border-radius: 5px; padding: 4px 9px; }}
QToolButton:hover {{ background: {C.LINE}; }}
QToolButton:pressed {{ background: {C.COMMENT}; }}
QToolButton:checked {{ background: {C.ORANGE}; color: {C.BG}; font-weight: bold; }}
QMenuBar {{ background: {C.BG_DARKER}; }}
QMenuBar::item {{ padding: 4px 10px; background: transparent; }}
QMenuBar::item:selected {{ background: {C.LINE}; border-radius: 4px; }}
QMenu {{ background: {C.BG_DARK}; border: 1px solid {C.LINE}; padding: 4px; }}
QMenu::item {{ padding: 5px 26px 5px 14px; border-radius: 4px; }}
QMenu::item:selected {{ background: {C.LINE}; }}
QMenu::item:disabled {{ color: {C.COMMENT}; }}
QMenu::separator {{ height: 1px; background: {C.LINE}; margin: 4px 6px; }}
QLineEdit, QPlainTextEdit, QSpinBox, QDoubleSpinBox, QComboBox {{
    background: {C.BG_DARK}; border: 1px solid {C.LINE}; border-radius: 4px;
    padding: 3px 5px; selection-background-color: {C.COMMENT}; }}
QLineEdit:focus, QPlainTextEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus {{
    border: 1px solid {C.PURPLE}; }}
QLineEdit:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled, QComboBox:disabled {{ color: {C.COMMENT}; }}
QLineEdit[invalid="true"], QPlainTextEdit[invalid="true"] {{ border: 1px solid {C.RED}; }}
QAbstractSpinBox::up-button, QAbstractSpinBox::down-button {{ width: 0px; border: none; image: none; }}
QComboBox::drop-down {{ border: none; width: 16px; }}
QComboBox::down-arrow {{ image: url(@ARROW@); width: 10px; height: 10px; margin-right: 6px; }}
QComboBox QAbstractItemView {{ background: {C.BG_DARK}; border: 1px solid {C.LINE};
    selection-background-color: {C.LINE}; outline: none; }}
QPushButton {{ background: {C.LINE}; border: none; border-radius: 5px; padding: 5px 12px; }}
QPushButton:hover {{ background: {C.COMMENT}; }}
QPushButton:disabled {{ color: {C.COMMENT}; background: {C.BG_LIGHT}; }}
QPushButton#primary {{ background: {C.PURPLE}; color: {C.BG}; font-weight: bold; }}
QPushButton#primary:hover {{ background: {C.PINK}; }}
QPushButton#chip {{ background: {C.BG_DARK}; border: 1px solid {C.LINE}; padding: 2px 8px;
    font-family: monospace; }}
QPushButton#chip:hover {{ border-color: {C.PURPLE}; }}
QCheckBox::indicator {{ width: 14px; height: 14px; border: 1px solid {C.COMMENT};
    border-radius: 3px; background: {C.BG_DARK}; }}
QCheckBox::indicator:checked {{ background: {C.GREEN}; border-color: {C.GREEN}; image: url(@CHECK@); }}
QCheckBox::indicator:disabled {{ border-color: {C.LINE}; }}
QTableWidget {{ background: {C.BG}; alternate-background-color: {C.BG_LIGHT};
    border: 1px solid {C.LINE}; border-radius: 4px; gridline-color: transparent; }}
QTableWidget QLineEdit {{ border: 1px solid transparent; background: transparent; }}
QTableWidget QLineEdit:focus {{ border: 1px solid {C.PURPLE}; background: {C.BG_DARK}; }}
QTableWidget QLineEdit[invalid="true"] {{ border: 1px solid {C.RED}; }}
QHeaderView {{ background: {C.BG_DARKER}; }}
QHeaderView::section {{ background: {C.BG_DARKER}; color: {C.COMMENT}; border: none;
    padding: 5px 6px; font-weight: bold; }}
QTableCornerButton::section {{ background: {C.BG_DARKER}; border: none; }}
QTabWidget::pane {{ border: none; }}
QTabBar::tab {{ background: transparent; color: {C.COMMENT}; padding: 7px 14px;
    border-bottom: 2px solid transparent; }}
QTabBar::tab:selected {{ color: {C.FG}; border-bottom: 2px solid {C.PURPLE}; }}
QTabBar::tab:hover {{ color: {C.FG}; }}
QGroupBox {{ border: 1px solid {C.LINE}; border-radius: 6px; margin-top: 16px; padding: 8px 6px 6px 6px; }}
QGroupBox::title {{ subcontrol-origin: margin; left: 10px; padding: 0 4px; color: {C.PURPLE}; }}
QListWidget {{ background: {C.BG_DARK}; border: 1px solid {C.LINE}; border-radius: 4px; outline: none; }}
QListWidget::item {{ padding: 3px 4px; }}
QListWidget::item:selected {{ background: {C.LINE}; }}
QListWidget::item:hover {{ background: {C.BG_LIGHT}; }}
QScrollArea {{ border: none; }}
QScrollBar:vertical {{ background: transparent; width: 10px; margin: 0; }}
QScrollBar:horizontal {{ background: transparent; height: 10px; margin: 0; }}
QScrollBar::handle {{ background: {C.LINE}; border-radius: 4px; min-height: 24px; min-width: 24px; }}
QScrollBar::handle:hover {{ background: {C.COMMENT}; }}
QScrollBar::add-line, QScrollBar::sub-line {{ height: 0; width: 0; }}
QScrollBar::add-page, QScrollBar::sub-page {{ background: none; }}
QStatusBar {{ background: {C.BG_DARKER}; color: {C.COMMENT}; }}
QStatusBar QLabel {{ padding: 0 8px; }}
QToolTip {{ background: {C.BG_DARK}; color: {C.FG}; border: 1px solid {C.PURPLE}; padding: 4px; }}
QDialog {{ background: {C.BG}; }}
"""


def mono_font(pt: float = 9.5) -> QtGui.QFont:
    f = QtGui.QFontDatabase.systemFont(QtGui.QFontDatabase.SystemFont.FixedFont)
    f.setPointSizeF(pt)
    return f


def set_invalid(w: QtWidgets.QWidget, invalid: bool):
    if w.property("invalid") != invalid:
        w.setProperty("invalid", invalid)
        w.style().unpolish(w)
        w.style().polish(w)


# =============================================================================
# Types & values
# =============================================================================
SIGNAL_TYPES = [
    "bool",
    "int",
    "float",
    "string",
    "list[bool]",
    "list[int]",
    "vector",
    "RigidTransform",
    "RotationMatrix",
    "custom",
]
SIZED_TYPES = {"list[bool]", "list[int]", "vector"}

BUILTIN_NAMES = {
    "t": "simulation time [s]",
    "time_in_state": "time since the current state was entered [s]",
    "context_time": "Drake context time, context.get_time() [s]",
}
# Built-ins shown as locked, read-only rows in the Signals tables:
# kind -> [(name, type, default text, description)]
LOCKED_SIGNALS = {
    "variable": [
        ("context_time", "float", "context.get_time()", "built-in · read-only"),
    ],
}
ALLOWED_FUNCS = {
    "abs",
    "min",
    "max",
    "all",
    "any",
    "len",
    "round",
    "sum",
    "bool",
    "int",
    "float",
    "np",
    "math",
    "RigidTransform",
    "RotationMatrix",
    "RollPitchYaw",
    "True",
    "False",
    "None",
}
RESERVED = set(BUILTIN_NAMES) | ALLOWED_FUNCS | set(keyword.kwlist) | {"state"}
IDENT_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")


def type_label(t: str, size: int) -> str:
    return (
        f"{t}[{size}]"
        if t == "vector"
        else (f"{t[:-1]}, {size}]" if t in SIZED_TYPES else t)
    )


def default_value(t: str, size: int = 1):
    size = max(1, int(size))
    return {
        "bool": False,
        "int": 0,
        "float": 0.0,
        "string": "",
        "list[bool]": [False] * size,
        "list[int]": [0] * size,
        "vector": [0.0] * size,
        "RigidTransform": {"xyz": [0.0, 0.0, 0.0], "rpy_deg": [0.0, 0.0, 0.0]},
        "RotationMatrix": {"rpy_deg": [0.0, 0.0, 0.0]},
    }.get(t, "None")


def _is_num(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def coerce_value(v, t: str, size: int = 1):
    """Best-effort conversion of v to type t (used when a signal's type changes)."""
    d = default_value(t, size)
    try:
        if t == "bool":
            return bool(v) if isinstance(v, (bool, int, float)) else d
        if t == "int":
            return int(v) if isinstance(v, (bool, int, float)) else d
        if t == "float":
            return float(v) if isinstance(v, (bool, int, float)) else d
        if t == "string":
            return v if isinstance(v, str) else d
        if t in SIZED_TYPES:
            if not isinstance(v, list):
                v = [v] if isinstance(v, (bool, int, float)) else []
            conv = {"list[bool]": bool, "list[int]": int, "vector": float}[t]
            out = [conv(x) for x in v if isinstance(x, (bool, int, float))][:size]
            return out + d[len(out) :]
        if t == "RigidTransform":
            if isinstance(v, dict):
                return {
                    "xyz": [float(x) for x in v.get("xyz", d["xyz"])][:3],
                    "rpy_deg": [float(x) for x in v.get("rpy_deg", d["rpy_deg"])][:3],
                }
            return d
        if t == "RotationMatrix":
            if isinstance(v, dict):
                return {
                    "rpy_deg": [float(x) for x in v.get("rpy_deg", d["rpy_deg"])][:3]
                }
            return d
        if t == "custom":
            return v if isinstance(v, str) else d
    except (TypeError, ValueError):
        pass
    return d


def _f(x) -> str:
    return repr(float(x))


def value_to_expr(t: str, v) -> str:
    """Python expression that reconstructs the value at runtime."""
    if t == "bool":
        return "True" if v else "False"
    if t == "int":
        return str(int(v))
    if t == "float":
        return _f(v)
    if t == "string":
        return repr(v)
    if t == "list[bool]":
        return "[" + ", ".join("True" if x else "False" for x in v) + "]"
    if t == "list[int]":
        return "[" + ", ".join(str(int(x)) for x in v) + "]"
    if t == "vector":
        return "np.array([" + ", ".join(_f(x) for x in v) + "])"
    if t == "RigidTransform":
        r = ", ".join(_f(x) for x in v["rpy_deg"])
        p = ", ".join(_f(x) for x in v["xyz"])
        return f"RigidTransform(RollPitchYaw(np.deg2rad([{r}])), [{p}])"
    if t == "RotationMatrix":
        r = ", ".join(_f(x) for x in v["rpy_deg"])
        return f"RotationMatrix(RollPitchYaw(np.deg2rad([{r}])))"
    return str(v)


def _g(x) -> str:
    return f"{x:g}"


def value_display(t: str, v) -> str:
    """Short human-readable form for the canvas."""
    if t == "bool":
        return "True" if v else "False"
    if t in ("int", "float"):
        return _g(v)
    if t == "string":
        return repr(v)
    if t == "list[bool]":
        return "[" + ", ".join("T" if x else "F" for x in v) + "]"
    if t in ("list[int]", "vector"):
        return "[" + ", ".join(_g(x) for x in v) + "]"
    if t == "RigidTransform":
        return f"p[{', '.join(_g(x) for x in v['xyz'])}] rpy[{', '.join(_g(x) for x in v['rpy_deg'])}]°"
    if t == "RotationMatrix":
        return f"rpy[{', '.join(_g(x) for x in v['rpy_deg'])}]°"
    return str(v)


def check_expr(expr: str, known: set[str]) -> tuple[bool, str]:
    """Syntax + name check of a Python expression. Returns (ok, message)."""
    expr = expr.strip()
    if not expr:
        return True, "Empty"
    try:
        tree = ast.parse(expr, mode="eval")
    except SyntaxError as e:
        return False, f"Syntax error: {e.msg}" + (
            f" (col {e.offset})" if e.offset else ""
        )
    loads, stores = set(), set()
    for n in ast.walk(tree):
        if isinstance(n, ast.Name):
            (loads if isinstance(n.ctx, ast.Load) else stores).add(n.id)
        elif isinstance(n, ast.Attribute) and n.attr.startswith("__"):
            return False, "Dunder attributes are not allowed"
        elif isinstance(n, ast.arg):
            stores.add(n.arg)
    unknown = sorted(loads - stores - known - ALLOWED_FUNCS)
    if unknown:
        return False, "Unknown name(s): " + ", ".join(unknown)
    return True, "Valid expression"


def normalize_expr(text: str) -> str:
    return " ".join(text.split())


# =============================================================================
# Data model
# =============================================================================
@dataclass
class SignalDef:
    name: str
    kind: str  # input | output | variable
    type: str = "bool"
    size: int = 1
    default: object = None
    description: str = ""

    def __post_init__(self):
        self.size = max(1, int(self.size))
        self.default = (
            default_value(self.type, self.size)
            if self.default is None
            else coerce_value(self.default, self.type, self.size)
        )


@dataclass
class Assignment:
    mode: str = "const"  # const | expr
    value: object = None
    expr: str = ""


@dataclass
class StateData:
    name: str
    x: float = 0.0
    y: float = 0.0
    description: str = ""
    assignments: dict = field(default_factory=dict)  # signal name -> Assignment


@dataclass
class TransitionData:
    source: str = ""
    target: str = ""
    cond: str = ""
    event: str = ""
    description: str = ""
    actions: dict = field(default_factory=dict)  # variable name -> Assignment


@dataclass
class Machine:
    name: str = "StateMachine"
    signals: list = field(default_factory=list)
    states: list = field(default_factory=list)
    transitions: list = field(default_factory=list)
    initial: str | None = None


# =============================================================================
# SCXML I/O
# =============================================================================
SCXML_NS = "http://www.w3.org/2005/07/scxml"
DK_NS = "urn:drake-scxml-editor:1"
ET.register_namespace("", SCXML_NS)
ET.register_namespace("dk", DK_NS)


def _q(tag):
    return f"{{{SCXML_NS}}}{tag}"


def _dk(a):
    return f"{{{DK_NS}}}{a}"


def _local(tag):
    return tag.rsplit("}", 1)[-1]


def _write_assign(parent, name, a: Assignment, sig: SignalDef):
    expr = a.expr if a.mode == "expr" else value_to_expr(sig.type, a.value)
    attrs = {"location": name, "expr": expr, _dk("mode"): a.mode}
    if a.value is not None:
        attrs[_dk("value")] = json.dumps(a.value)
    ET.SubElement(parent, _q("assign"), attrs)


def write_scxml(path, m: Machine):
    attrs = {"version": "1.0", "datamodel": "python", "name": m.name}
    if m.initial:
        attrs["initial"] = m.initial
    root = ET.Element(_q("scxml"), attrs)
    sigs = {s.name: s for s in m.signals}
    order = [s.name for s in m.signals]
    if m.signals:
        dm = ET.SubElement(root, _q("datamodel"))
        for s in m.signals:
            a = {
                "id": s.name,
                "expr": value_to_expr(s.type, s.default),
                _dk("kind"): s.kind,
                _dk("type"): s.type,
            }
            if s.type in SIZED_TYPES:
                a[_dk("size")] = str(s.size)
            a[_dk("default")] = json.dumps(s.default)
            if s.description:
                a[_dk("description")] = s.description
            ET.SubElement(dm, _q("data"), a)
    for st in m.states:
        a = {"id": st.name, _dk("x"): f"{st.x:.0f}", _dk("y"): f"{st.y:.0f}"}
        if st.description:
            a[_dk("description")] = st.description
        el = ET.SubElement(root, _q("state"), a)
        names = [n for n in order if n in st.assignments]
        if names:
            oe = ET.SubElement(el, _q("onentry"))
            for n in names:
                _write_assign(oe, n, st.assignments[n], sigs[n])
        for tr in (t for t in m.transitions if t.source == st.name):
            ta = {"target": tr.target}
            if tr.event.strip():
                ta["event"] = tr.event.strip()
            if tr.cond.strip():
                ta["cond"] = tr.cond.strip()
            if tr.description:
                ta[_dk("description")] = tr.description
            te = ET.SubElement(el, _q("transition"), ta)
            for n in (n for n in order if n in tr.actions):
                _write_assign(te, n, tr.actions[n], sigs[n])
    tree = ET.ElementTree(root)
    ET.indent(tree, "  ")
    tree.write(path, encoding="utf-8", xml_declaration=True)


def read_scxml(path) -> tuple[Machine, list[str]]:
    """Returns the machine and a list of warnings."""
    warnings = []
    root = ET.parse(path).getroot()
    if _local(root.tag) != "scxml":
        raise ValueError("Root element is not <scxml>")
    m = Machine(name=root.get("name") or Path(path).stem)
    sigs: dict[str, SignalDef] = {}

    for dm in (c for c in root if _local(c.tag) == "datamodel"):
        for d in (c for c in dm if _local(c.tag) == "data"):
            name = d.get("id")
            if not name:
                continue
            if name in BUILTIN_NAMES:
                warnings.append(f"'{name}' is a built-in and was ignored")
                continue
            t = d.get(_dk("type"), "custom")
            if t not in SIGNAL_TYPES:
                t = "custom"
            size = int(d.get(_dk("size"), "1"))
            raw = d.get(_dk("default"))
            if raw is not None:
                default = json.loads(raw)
            else:
                default = d.get("expr", "None") if t == "custom" else None
            sigs[name] = SignalDef(
                name,
                d.get(_dk("kind"), "variable"),
                t,
                size,
                default,
                d.get(_dk("description"), ""),
            )

    def read_assign(el) -> tuple[str, Assignment]:
        name = el.get("location", "")
        if name in BUILTIN_NAMES:
            warnings.append(f"Assignment to built-in '{name}' ignored")
            return None, None
        sig = sigs.get(name)
        if sig is None:
            sig = sigs[name] = SignalDef(name, "variable", "custom")
            warnings.append(
                f"'{name}' was assigned but not declared - added as custom variable"
            )
        mode = el.get(_dk("mode")) or "expr"
        raw = el.get(_dk("value"))
        value = (
            coerce_value(json.loads(raw), sig.type, sig.size)
            if raw
            else copy.deepcopy(sig.default)
        )
        expr = el.get("expr", "") if mode == "expr" else ""
        return name, Assignment(mode, value, expr)

    placed = []
    for el in (c for c in root if _local(c.tag) in ("state", "final")):
        name = el.get("id") or f"State{len(m.states) + 1}"
        x, y = el.get(_dk("x")), el.get(_dk("y"))
        st = StateData(
            name, float(x or 0), float(y or 0), el.get(_dk("description"), "")
        )
        placed.append(x is not None and y is not None)
        for c in el:
            tag = _local(c.tag)
            if tag == "onentry":
                for a in (a for a in c if _local(a.tag) == "assign"):
                    n, asg = read_assign(a)
                    if n is not None:
                        st.assignments[n] = asg
            elif tag == "transition":
                target = (c.get("target") or "").split()
                if not target:
                    warnings.append(f"Targetless transition in '{name}' skipped")
                    continue
                tr = TransitionData(
                    name,
                    target[0],
                    c.get("cond", ""),
                    c.get("event", ""),
                    c.get(_dk("description"), ""),
                )
                for a in (a for a in c if _local(a.tag) == "assign"):
                    n, asg = read_assign(a)
                    if n is not None:
                        tr.actions[n] = asg
                m.transitions.append(tr)
            elif tag in ("state", "parallel", "final"):
                warnings.append(
                    f"Nested state inside '{name}' ignored (only flat machines supported)"
                )
        m.states.append(st)

    # auto-layout states that have no stored position
    for i, (st, ok) in enumerate(zip(m.states, placed)):
        if not ok:
            st.x, st.y = 60 + (i % 4) * 300, 60 + (i // 4) * 220

    names = {s.name for s in m.states}
    m.transitions = [t for t in m.transitions if t.target in names]
    init = (root.get("initial") or "").split()
    if not init:
        for c in root:
            if _local(c.tag) == "initial":
                tr = next((x for x in c if _local(x.tag) == "transition"), None)
                init = (tr.get("target") or "").split() if tr is not None else []
    m.initial = (
        init[0]
        if init and init[0] in names
        else (m.states[0].name if m.states else None)
    )
    m.signals = list(sigs.values())
    return m, warnings


def validate_machine(m: Machine) -> list[str]:
    issues = []
    if not m.states:
        return ["Machine has no states"]
    if not m.initial:
        issues.append("No initial state set")
    known = {s.name for s in m.signals} | set(BUILTIN_NAMES)
    sigs = {s.name: s for s in m.signals}
    for st in m.states:
        for n, a in st.assignments.items():
            if a.mode == "expr":
                ok, msg = check_expr(a.expr, known)
                if not a.expr.strip():
                    issues.append(f"State '{st.name}': empty expression for '{n}'")
                elif not ok:
                    issues.append(f"State '{st.name}', '{n}': {msg}")
    for tr in m.transitions:
        ok, msg = check_expr(tr.cond, known)
        if not ok:
            issues.append(f"Transition {tr.source} → {tr.target}: {msg}")
        for n, a in tr.actions.items():
            if a.mode == "expr" and not check_expr(a.expr, known)[0]:
                issues.append(
                    f"Transition {tr.source} → {tr.target}, action '{n}': invalid expression"
                )
            if n in sigs and sigs[n].kind != "variable":
                issues.append(
                    f"Transition {tr.source} → {tr.target}: assigns non-variable '{n}'"
                )
    if m.initial:
        reach, todo = {m.initial}, [m.initial]
        while todo:
            s = todo.pop()
            for tr in m.transitions:
                if tr.source == s and tr.target not in reach:
                    reach.add(tr.target)
                    todo.append(tr.target)
        for st in m.states:
            if st.name not in reach:
                issues.append(
                    f"State '{st.name}' is unreachable from the initial state"
                )
    return issues


# =============================================================================
# Small widgets
# =============================================================================
class SpinBox(QtWidgets.QSpinBox):
    def __init__(self, *a):
        super().__init__(*a)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

    def wheelEvent(self, e):
        super().wheelEvent(e) if self.hasFocus() else e.ignore()


class DoubleSpinBox(QtWidgets.QDoubleSpinBox):
    def __init__(self, *a):
        super().__init__(*a)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

    def wheelEvent(self, e):
        super().wheelEvent(e) if self.hasFocus() else e.ignore()


class ComboBox(QtWidgets.QComboBox):
    def __init__(self, *a):
        super().__init__(*a)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

    def wheelEvent(self, e):
        super().wheelEvent(e) if self.hasFocus() else e.ignore()


def heading(text):
    lab = QtWidgets.QLabel(text.upper())
    lab.setObjectName("heading")
    return lab


def muted(text):
    lab = QtWidgets.QLabel(text)
    lab.setObjectName("muted")
    lab.setWordWrap(True)
    return lab


class ValueEditor(QtWidgets.QWidget):
    """Typed editor for a constant value."""

    valueChanged = QtCore.Signal()

    def __init__(self, vtype: str, size: int = 1, value=None, parent=None):
        super().__init__(parent)
        self.vtype, self.size = vtype, max(1, int(size))
        self._value = coerce_value(
            default_value(vtype, self.size) if value is None else value,
            vtype,
            self.size,
        )
        lay = QtWidgets.QHBoxLayout(self)
        lay.setContentsMargins(2, 1, 2, 1)
        lay.setSpacing(4)
        t, v = vtype, self._value

        if t == "bool":
            cb = QtWidgets.QCheckBox("True" if v else "False")
            cb.setChecked(v)
            cb.toggled.connect(
                lambda c: (cb.setText("True" if c else "False"), self._set(c))
            )
            lay.addWidget(cb)
            lay.addStretch()
        elif t == "int":
            sb = SpinBox()
            sb.setRange(-2_000_000_000, 2_000_000_000)
            sb.setValue(v)
            sb.valueChanged.connect(self._set)
            lay.addWidget(sb)
        elif t == "float":
            sb = DoubleSpinBox()
            sb.setRange(-1e9, 1e9)
            sb.setDecimals(6)
            sb.setStepType(QtWidgets.QAbstractSpinBox.StepType.AdaptiveDecimalStepType)
            sb.setValue(v)
            sb.valueChanged.connect(self._set)
            lay.addWidget(sb)
        elif t in ("string", "custom"):
            le = QtWidgets.QLineEdit(v)
            if t == "custom":
                le.setFont(mono_font())
                le.setPlaceholderText("python expression, e.g. MyType()")
            le.textChanged.connect(self._set)
            lay.addWidget(le)
        elif t == "list[bool]" and self.size <= 12:
            self._cbs = []
            for i, x in enumerate(v):
                cb = QtWidgets.QCheckBox()
                cb.setChecked(x)
                cb.setToolTip(f"[{i}]")
                cb.toggled.connect(
                    lambda *_: self._set([c.isChecked() for c in self._cbs])
                )
                self._cbs.append(cb)
                lay.addWidget(cb)
            lay.addStretch()
        elif t in SIZED_TYPES:
            le = QtWidgets.QLineEdit(self._list_text(v))
            le.setFont(mono_font())
            le.setPlaceholderText(f"{self.size} comma-separated values")
            le.textChanged.connect(lambda s, le=le: self._parse_list(le, s))
            le.setCursorPosition(0)
            lay.addWidget(le)
        elif t in ("RigidTransform", "RotationMatrix"):
            grid = QtWidgets.QGridLayout()
            grid.setContentsMargins(0, 0, 0, 0)
            grid.setHorizontalSpacing(4)
            grid.setVerticalSpacing(2)
            self._spins = {}
            rows = (
                [("xyz", ["x", "y", "z"], "", 3, 1e4)] if t == "RigidTransform" else []
            ) + [("rpy_deg", ["r°", "p°", "y°"], "", 1, 360.0)]
            for r, (key, labels, suffix, dec, rng) in enumerate(rows):
                spins = []
                for c, lab in enumerate(labels):
                    sb = DoubleSpinBox()
                    sb.setPrefix(f"{lab} ")
                    sb.setToolTip(
                        "position [m]" if key == "xyz" else "roll / pitch / yaw [deg]"
                    )
                    sb.setRange(-rng, rng)
                    sb.setDecimals(dec)
                    sb.setSuffix(suffix)
                    sb.setMinimumWidth(64)
                    sb.setStyleSheet("padding: 2px 3px;")
                    sb.setValue(v[key][c])
                    sb.valueChanged.connect(self._from_pose)
                    spins.append(sb)
                    grid.addWidget(sb, r, c)
                self._spins[key] = spins
            lay.addLayout(grid)

    def _set(self, v):
        self._value = v
        self.valueChanged.emit()

    def _from_pose(self):
        self._set({k: [s.value() for s in spins] for k, spins in self._spins.items()})

    @staticmethod
    def _list_text(v):
        return ", ".join(
            ("True" if x else "False") if isinstance(x, bool) else _g(x) for x in v
        )

    def _parse_list(self, le, text):
        try:
            v = ast.literal_eval("[" + text + "]")
            ok = isinstance(v, list) and len(v) == self.size
            if ok and self.vtype == "list[bool]":
                ok = all(isinstance(x, bool) or x in (0, 1) for x in v)
                v = [bool(x) for x in v]
            elif ok and self.vtype == "list[int]":
                ok = all(isinstance(x, int) for x in v)
                v = [int(x) for x in v]
            elif ok:
                ok = all(isinstance(x, (int, float)) for x in v)
                v = [float(x) for x in v]
        except Exception:
            ok = False
        set_invalid(le, not ok)
        le.setToolTip("" if ok else f"Expected {self.size} values of type {self.vtype}")
        if ok:
            self._set(v)

    def value(self):
        return copy.deepcopy(self._value)


class AssignmentTable(QtWidgets.QTableWidget):
    """Rows of (set?, signal, mode, value) editing a dict name -> Assignment in place."""

    changed = QtCore.Signal()

    def __init__(self, parent=None):
        super().__init__(0, 4, parent)
        self.setHorizontalHeaderLabels(["", "Signal", "Mode", "Value"])
        hh = self.horizontalHeader()
        hh.setSectionResizeMode(0, QtWidgets.QHeaderView.ResizeMode.Fixed)
        hh.resizeSection(0, 28)
        hh.setSectionResizeMode(1, QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        hh.setSectionResizeMode(2, QtWidgets.QHeaderView.ResizeMode.Fixed)
        hh.resizeSection(2, 68)
        hh.setSectionResizeMode(3, QtWidgets.QHeaderView.ResizeMode.Stretch)
        self.verticalHeader().hide()
        self.setSelectionMode(QtWidgets.QAbstractItemView.SelectionMode.NoSelection)
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.setAlternatingRowColors(True)
        self.setShowGrid(False)
        self.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self._assign: dict = {}
        self._known: set = set()

    def load(self, signals: list[SignalDef], assignments: dict, known: set):
        self._assign, self._known = assignments, known
        self.clearContents()
        self.setRowCount(len(signals))
        for r, sig in enumerate(signals):
            self._build_row(r, sig)
        h = (
            self.horizontalHeader().height()
            + sum(self.rowHeight(r) for r in range(self.rowCount()))
            + 4
        )
        self.setFixedHeight(h)

    def _build_row(self, r, sig: SignalDef):
        a = self._assign.get(sig.name)
        cb = QtWidgets.QCheckBox()
        cb.setChecked(a is not None)
        cb.setToolTip("Set this signal")
        wrap = QtWidgets.QWidget()
        wl = QtWidgets.QHBoxLayout(wrap)
        wl.setContentsMargins(0, 0, 0, 0)
        wl.addWidget(cb, alignment=Qt.AlignmentFlag.AlignCenter)
        self.setCellWidget(r, 0, wrap)

        lab = QtWidgets.QLabel(
            f'<span style="color:{KIND_COLOR[sig.kind]}">{sig.name}</span>'
            f'<br><span style="color:{C.COMMENT}; font-size:8pt">{type_label(sig.type, sig.size)}</span>'
        )
        lab.setContentsMargins(4, 0, 6, 0)
        self.setCellWidget(r, 1, lab)

        mode = ComboBox()
        mode.addItems(["Value", "Expr"])
        mode.setToolTip("Value: constant.  Expr: Python expression evaluated on entry")
        mode.setCurrentIndex(1 if a and a.mode == "expr" else 0)
        self.setCellWidget(r, 2, mode)

        stack = QtWidgets.QStackedWidget()
        ve = ValueEditor(
            sig.type, sig.size, a.value if a and a.value is not None else sig.default
        )
        ee = QtWidgets.QLineEdit(a.expr if a else "")
        ee.setFont(mono_font())
        ee.setPlaceholderText("e.g. goal_pose if ready else home_pose")
        stack.addWidget(ve)
        stack.addWidget(ee)
        stack.setCurrentIndex(mode.currentIndex())
        self.setCellWidget(r, 3, stack)

        def validate():
            ok, msg = check_expr(ee.text(), self._known)
            empty = not ee.text().strip()
            set_invalid(
                ee, (not ok) or (empty and cb.isChecked() and mode.currentIndex() == 1)
            )
            ee.setToolTip("Expression required" if empty else msg)

        def commit():
            on = cb.isChecked()
            if on:
                self._assign[sig.name] = Assignment(
                    "expr" if mode.currentIndex() == 1 else "const",
                    ve.value(),
                    normalize_expr(ee.text()),
                )
            else:
                self._assign.pop(sig.name, None)
            mode.setEnabled(on)
            stack.setEnabled(on)
            stack.setCurrentIndex(mode.currentIndex())
            validate()
            self.changed.emit()

        mode.setEnabled(a is not None)
        stack.setEnabled(a is not None)
        validate()
        cb.toggled.connect(lambda *_: commit())
        mode.currentIndexChanged.connect(lambda *_: commit())
        ve.valueChanged.connect(lambda: cb.isChecked() and commit())
        ee.textChanged.connect(lambda *_: cb.isChecked() and commit() or validate())
        self.setRowHeight(r, max(40, ve.sizeHint().height() + 8))


class ExprHighlighter(QtGui.QSyntaxHighlighter):
    def __init__(self, doc, names_by_kind: dict):
        super().__init__(doc)
        self.set_names(names_by_kind)

    def set_names(self, names_by_kind: dict):
        def fmt(color, bold=False, italic=False):
            f = QtGui.QTextCharFormat()
            f.setForeground(QtGui.QColor(color))
            if bold:
                f.setFontWeight(QtGui.QFont.Weight.Bold)
            f.setFontItalic(italic)
            return f

        self.rules = [
            (
                re.compile(r"\b(and|or|not|in|is|if|else|True|False|None)\b"),
                fmt(C.PINK, bold=True),
            ),
            (re.compile(r"\b\d+(\.\d*)?([eE][-+]?\d+)?\b"), fmt(C.PURPLE)),
            (re.compile(r"[<>=!]=?|[+\-*/%]"), fmt(C.PINK)),
            (
                re.compile(
                    r"\b("
                    + "|".join(sorted(ALLOWED_FUNCS | set(BUILTIN_NAMES)))
                    + r")\b"
                ),
                fmt(C.GREEN, italic=True),
            ),
        ]
        for kind, names in names_by_kind.items():
            if names:
                self.rules.append(
                    (
                        re.compile(
                            r"(?<![\w.])(" + "|".join(map(re.escape, names)) + r")\b"
                        ),
                        fmt(KIND_COLOR[kind]),
                    )
                )
        self.rules.append((re.compile(r"(\"[^\"]*\"|'[^']*')"), fmt(C.YELLOW)))
        self.rehighlight()

    def highlightBlock(self, text):
        for rx, f in self.rules:
            for m in rx.finditer(text):
                self.setFormat(m.start(), m.end() - m.start(), f)


# =============================================================================
# Graphics items
# =============================================================================
class StateItem(QtWidgets.QGraphicsObject):
    W, HEADER, ROW, PAD, MAX_ROWS, HANDLE_R = 230, 34, 19, 8, 8, 6

    def __init__(self, data: StateData, doc: "Document"):
        super().__init__()
        self.data, self.doc = data, doc
        self.transitions: list[TransitionItem] = []
        self.is_initial = self.is_active = self._hover = self._drop = (
            self._connecting
        ) = False
        self._rows: list = []
        self._h = self.HEADER + 26
        self._title_font = QtGui.QFont()
        self._title_font.setPointSizeF(10.5)
        self._title_font.setBold(True)
        self._mono = mono_font(8.5)
        self.setFlags(
            QtWidgets.QGraphicsItem.GraphicsItemFlag.ItemIsMovable
            | QtWidgets.QGraphicsItem.GraphicsItemFlag.ItemIsSelectable
            | QtWidgets.QGraphicsItem.GraphicsItemFlag.ItemSendsGeometryChanges
        )
        self.setAcceptHoverEvents(True)
        self.setZValue(1)
        self.setPos(data.x, data.y)
        self.refresh()

    # geometry -----------------------------------------------------------
    def rect(self):
        return QRectF(0, 0, self.W, self._h)

    def scene_rect(self):
        return QRectF(self.pos(), QtCore.QSizeF(self.W, self._h))

    def boundingRect(self):
        return self.rect().adjusted(-40, -10, 10 + self.HANDLE_R, 10)

    def handle_pos(self):
        return QPointF(self.W, self.HEADER / 2)

    def _on_handle(self, pos):
        d = pos - self.handle_pos()
        return math.hypot(d.x(), d.y()) <= self.HANDLE_R + 4

    def refresh(self):
        self.prepareGeometryChange()
        self._rows = [
            (s, self.data.assignments[s.name])
            for s in self.doc.signals
            if s.kind in ("output", "variable") and s.name in self.data.assignments
        ]
        n = min(len(self._rows), self.MAX_ROWS) + (
            1 if len(self._rows) > self.MAX_ROWS else 0
        )
        self._h = self.HEADER + (n * self.ROW + 2 * self.PAD if n else 26)
        self.update()
        for t in self.transitions:
            t.update_path()

    DIM_OPACITY = 0.45  # inactive states while a live state is highlighted

    def set_active(self, on: bool, dim_others: bool = False):
        self.is_active = on
        self.setOpacity(self.DIM_OPACITY if (dim_others and not on) else 1.0)
        self.update()

    def set_drop_target(self, on: bool):
        if self._drop != on:
            self._drop = on
            self.update()

    # painting -----------------------------------------------------------
    def paint(self, p: QtGui.QPainter, opt, widget=None):
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        r, sel = self.rect(), self.isSelected()
        if self.is_active:
            glow = QtGui.QColor(C.YELLOW)
            glow.setAlpha(70)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(glow)
            p.drawRoundedRect(r.adjusted(-6, -6, 6, 6), 12, 12)
        path = QtGui.QPainterPath()
        path.addRoundedRect(r, 8, 8)
        p.fillPath(path, QtGui.QColor(C.BG_LIGHT))
        p.save()
        p.setClipPath(path)
        p.fillRect(QRectF(0, 0, self.W, self.HEADER), QtGui.QColor(C.LINE))
        p.restore()
        border = (
            C.YELLOW
            if self.is_active
            else C.CYAN
            if self._drop
            else C.PINK
            if sel
            else C.GREEN
            if self.is_initial
            else C.LINE
        )
        p.setPen(
            QtGui.QPen(
                QtGui.QColor(border),
                2.2 if (sel or self._drop or self.is_active) else 1.3,
            )
        )
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawPath(path)

        # title
        p.setFont(self._title_font)
        fm = QtGui.QFontMetrics(self._title_font)
        p.setPen(QtGui.QColor(C.GREEN if self.is_initial else C.FG))
        title = fm.elidedText(self.data.name, Qt.TextElideMode.ElideRight, self.W - 34)
        p.drawText(
            QRectF(12, 0, self.W - 30, self.HEADER),
            Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft,
            title,
        )

        # rows
        p.setFont(self._mono)
        fm = QtGui.QFontMetrics(self._mono)
        if not self._rows:
            p.setPen(QtGui.QColor(C.COMMENT))
            p.drawText(
                QRectF(12, self.HEADER, self.W - 24, 26),
                Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft,
                "no outputs set",
            )
        y = self.HEADER + self.PAD
        for sig, a in self._rows[: self.MAX_ROWS]:
            base = y + (self.ROW - fm.height()) / 2 + fm.ascent()
            x = 12.0
            p.setPen(QtGui.QColor(KIND_COLOR[sig.kind]))
            name = fm.elidedText(sig.name, Qt.TextElideMode.ElideRight, 95)
            p.drawText(QPointF(x, base), name)
            x += fm.horizontalAdvance(name)
            p.setPen(QtGui.QColor(C.COMMENT))
            p.drawText(QPointF(x, base), " = ")
            x += fm.horizontalAdvance(" = ")
            if a.mode == "expr":
                txt, col = "ƒ " + (a.expr or "?"), C.PINK
            else:
                txt, col = value_display(sig.type, a.value), C.YELLOW
            p.setPen(QtGui.QColor(col))
            p.drawText(
                QPointF(x, base),
                fm.elidedText(txt, Qt.TextElideMode.ElideRight, int(self.W - 12 - x)),
            )
            y += self.ROW
        if len(self._rows) > self.MAX_ROWS:
            p.setPen(QtGui.QColor(C.COMMENT))
            p.drawText(
                QPointF(12, y + fm.ascent()), f"+{len(self._rows) - self.MAX_ROWS} more"
            )

        # connection handle
        if self._hover or sel or self._connecting:
            p.setPen(QtGui.QPen(QtGui.QColor(C.BG_DARK), 2))
            p.setBrush(QtGui.QColor(C.PURPLE))
            p.drawEllipse(self.handle_pos(), self.HANDLE_R, self.HANDLE_R)

        # initial-state marker
        if self.is_initial:
            cy = self.HEADER / 2
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QtGui.QColor(C.GREEN))
            p.drawEllipse(QPointF(-30, cy), 5, 5)
            p.setPen(QtGui.QPen(QtGui.QColor(C.GREEN), 2))
            p.drawLine(QPointF(-25, cy), QPointF(-7, cy))
            p.setPen(Qt.PenStyle.NoPen)
            p.drawPolygon(
                QtGui.QPolygonF(
                    [QPointF(-2, cy), QPointF(-9, cy - 4.5), QPointF(-9, cy + 4.5)]
                )
            )

    # interaction --------------------------------------------------------
    def itemChange(self, change, value):
        GIC = QtWidgets.QGraphicsItem.GraphicsItemChange
        if change == GIC.ItemPositionChange:
            return QPointF(round(value.x() / 10) * 10, round(value.y() / 10) * 10)
        if change == GIC.ItemPositionHasChanged:
            self.data.x, self.data.y = self.pos().x(), self.pos().y()
            for t in self.transitions:
                t.update_path()
            if self.scene():
                self.scene().modified.emit()
        return super().itemChange(change, value)

    def hoverEnterEvent(self, e):
        self._hover = True
        self.update()

    def hoverMoveEvent(self, e):
        self.setCursor(
            Qt.CursorShape.CrossCursor
            if self._on_handle(e.pos())
            else Qt.CursorShape.ArrowCursor
        )

    def hoverLeaveEvent(self, e):
        self._hover = False
        self.unsetCursor()
        self.update()

    def mousePressEvent(self, e):
        if e.button() == Qt.MouseButton.LeftButton and (
            self._on_handle(e.pos())
            or e.modifiers() & Qt.KeyboardModifier.ShiftModifier
        ):
            self._connecting = True
            self.scene().begin_connection(self, e.scenePos())
            e.accept()
            return
        super().mousePressEvent(e)

    def mouseMoveEvent(self, e):
        if self._connecting:
            self.scene().update_connection(e.scenePos())
            return
        super().mouseMoveEvent(e)

    def mouseReleaseEvent(self, e):
        if self._connecting:
            self._connecting = False
            self.scene().end_connection(e.scenePos())
            self.update()
            return
        super().mouseReleaseEvent(e)

    def mouseDoubleClickEvent(self, e):
        self.scene().rename_requested.emit(self)


def _clip_to_rect(rect: QRectF, center: QPointF, toward: QPointF, gap=3.0) -> QPointF:
    dx, dy = toward.x() - center.x(), toward.y() - center.y()
    if abs(dx) < 1e-6 and abs(dy) < 1e-6:
        return center
    hw, hh = rect.width() / 2 + gap, rect.height() / 2 + gap
    tx = hw / abs(dx) if abs(dx) > 1e-6 else math.inf
    ty = hh / abs(dy) if abs(dy) > 1e-6 else math.inf
    t = min(tx, ty)
    return QPointF(center.x() + dx * t, center.y() + dy * t)


class TransitionItem(QtWidgets.QGraphicsObject):
    def __init__(self, src: StateItem, dst: StateItem, data: TransitionData):
        super().__init__()
        self.src, self.dst, self.data = src, dst, data
        self._path = QtGui.QPainterPath()
        self._arrow = QtGui.QPolygonF()
        self._shape = QtGui.QPainterPath()
        self._label_rect = QRectF()
        self._prefix = self._text = ""
        self._hover = self.is_live = False
        self._font = mono_font(8.5)
        self.setFlag(QtWidgets.QGraphicsItem.GraphicsItemFlag.ItemIsSelectable)
        self.setAcceptHoverEvents(True)
        self.setZValue(0)
        src.transitions.append(self)
        if dst is not src:
            dst.transitions.append(self)

    def detach(self):
        for s in (self.src, self.dst):
            if self in s.transitions:
                s.transitions.remove(self)

    def update_path(self):
        sc = self.scene()
        if sc is None:
            return
        self.prepareGeometryChange()
        ra = self.src.scene_rect()
        if self.src is self.dst:
            loops = [
                t for t in sc.transitions if t.src is self.src and t.dst is self.src
            ]
            k = loops.index(self) if self in loops else 0
            h, w = 55 + 30 * k, 26 + 12 * k
            cx, top = ra.center().x() - 30, ra.top()
            s, e = QPointF(cx + w, top - 2), QPointF(cx - w, top - 2)
            c1, c2 = QPointF(cx + w + 30, top - h), QPointF(cx - w - 30, top - h)
            path = QtGui.QPainterPath(s)
            path.cubicTo(c1, c2, e)
            tangent = e - c2
            mid = (s + c1 * 3 + c2 * 3 + e) / 8
        else:
            same = [
                t
                for t in sc.transitions
                if t.src is not t.dst
                and {id(t.src), id(t.dst)} == {id(self.src), id(self.dst)}
            ]
            n, k = len(same), same.index(self) if self in same else 0
            cp, cq = (
                same[0].src.scene_rect().center(),
                same[0].dst.scene_rect().center(),
            )
            d = cq - cp
            L = math.hypot(d.x(), d.y()) or 1.0
            nrm = QPointF(-d.y() / L, d.x() / L)
            offset = (k - (n - 1) / 2) * 50
            ac, bc = ra.center(), self.dst.scene_rect().center()
            ctrl = (cp + cq) / 2 + nrm * (offset * 2)
            s = _clip_to_rect(ra, ac, ctrl if offset else bc)
            e = _clip_to_rect(self.dst.scene_rect(), bc, ctrl if offset else ac, gap=4)
            if not offset:
                ctrl = (s + e) / 2
            path = QtGui.QPainterPath(s)
            path.quadTo(ctrl, e)
            tangent = e - ctrl
            mid = s * 0.25 + ctrl * 0.5 + e * 0.25

        tl = math.hypot(tangent.x(), tangent.y()) or 1.0
        u = QPointF(tangent.x() / tl, tangent.y() / tl)
        perp = QPointF(-u.y(), u.x())
        size = 11
        self._arrow = QtGui.QPolygonF(
            [
                e,
                e - u * size + perp * (size * 0.45),
                e - u * size - perp * (size * 0.45),
            ]
        )
        self._path = path

        outs = sc.outgoing(self.src)
        self._prefix = (
            f"{outs.index(self) + 1} " if len(outs) > 1 and self in outs else ""
        )
        cond = self.data.cond.strip()
        ev = self.data.event.strip()
        self._text = (f"{ev} " if ev else "") + (
            f"[{cond}]" if ev and cond else cond
        ) or "always"
        fm = QtGui.QFontMetrics(self._font)
        self._text = fm.elidedText(self._text, Qt.TextElideMode.ElideRight, 240)
        w = fm.horizontalAdvance(self._prefix + self._text) + 16
        hgt = fm.height() + 8
        self._label_rect = QRectF(mid.x() - w / 2, mid.y() - hgt / 2, w, hgt)

        stroker = QtGui.QPainterPathStroker()
        stroker.setWidth(12)
        shape = stroker.createStroke(path)
        shape.addRoundedRect(self._label_rect, 6, 6)
        shape.addPolygon(self._arrow)
        self._shape = shape
        self.update()

    def boundingRect(self):
        return self._shape.boundingRect().adjusted(-4, -4, 4, 4)

    def shape(self):
        return self._shape

    def paint(self, p: QtGui.QPainter, opt, widget=None):
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        sel = self.isSelected()
        col = QtGui.QColor(
            C.PINK if sel else C.CYAN if self._hover else C.ORANGE if self.is_live else C.PURPLE
        )
        pen = QtGui.QPen(col, 2.4 if (sel or self.is_live) else 1.8)
        pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        p.setPen(pen)
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawPath(self._path)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(col)
        p.drawPolygon(self._arrow)

        p.setBrush(QtGui.QColor(C.BG_DARK))
        p.setPen(QtGui.QPen(col if (sel or self._hover) else QtGui.QColor(C.LINE), 1.2))
        p.drawRoundedRect(self._label_rect, 6, 6)
        p.setFont(self._font)
        fm = QtGui.QFontMetrics(self._font)
        x = self._label_rect.left() + 8
        base = self._label_rect.top() + 4 + fm.ascent()
        if self._prefix:
            p.setPen(QtGui.QColor(C.ORANGE))
            p.drawText(QPointF(x, base), self._prefix)
            x += fm.horizontalAdvance(self._prefix)
        always = not self.data.cond.strip() and not self.data.event.strip()
        p.setPen(QtGui.QColor(C.COMMENT if always else C.FG))
        p.drawText(QPointF(x, base), self._text)

    def set_live(self, on: bool):
        if self.is_live != on:
            self.is_live = on
            if on:
                self.setOpacity(1.0)
            self.update()

    def hoverEnterEvent(self, e):
        self._hover = True
        self.setZValue(0.6)
        self.update()

    def hoverLeaveEvent(self, e):
        self._hover = False
        self.setZValue(0.5 if self.isSelected() else 0)
        self.update()

    def itemChange(self, change, value):
        if change == QtWidgets.QGraphicsItem.GraphicsItemChange.ItemSelectedHasChanged:
            self.setZValue(0.5 if value else 0)
        return super().itemChange(change, value)

    def mouseDoubleClickEvent(self, e):
        self.scene().edit_transition_requested.emit(self)


# =============================================================================
# Scene & view
# =============================================================================
class StateScene(QtWidgets.QGraphicsScene):
    modified = QtCore.Signal()
    rename_requested = QtCore.Signal(object)
    edit_transition_requested = QtCore.Signal(object)

    def __init__(self, doc: "Document"):
        super().__init__()
        self.doc = doc
        self.setSceneRect(-5000, -5000, 10000, 10000)
        self.states: list[StateItem] = []
        self.transitions: list[TransitionItem] = []
        self.initial: StateItem | None = None
        self._temp = None
        self._conn_src = None
        self._conn_start = QPointF()

    def drawBackground(self, p: QtGui.QPainter, rect: QRectF):
        p.fillRect(rect, QtGui.QColor(C.BG))
        scale = p.worldTransform().m11()
        step = 20 if scale > 0.6 else 100
        left, top = (
            int(math.floor(rect.left() / step) * step),
            int(math.floor(rect.top() / step) * step),
        )
        minor, major = QtGui.QColor("#30323f"), QtGui.QColor("#3a3d4e")
        pts_minor, pts_major = [], []
        for x in range(left, int(rect.right()) + step, step):
            for y in range(top, int(rect.bottom()) + step, step):
                (pts_major if x % 100 == 0 and y % 100 == 0 else pts_minor).append(
                    QPointF(x, y)
                )
        p.setPen(QtGui.QPen(minor, 1.5 / max(scale, 0.01)))
        p.drawPoints(pts_minor)
        p.setPen(QtGui.QPen(major, 2.5 / max(scale, 0.01)))
        p.drawPoints(pts_major)

    # model ops ----------------------------------------------------------
    def add_state(self, data: StateData) -> StateItem:
        item = StateItem(data, self.doc)
        self.addItem(item)
        self.states.append(item)
        if self.initial is None:
            self.set_initial(item)
        return item

    def add_transition(
        self, src: StateItem, dst: StateItem, data: TransitionData | None = None
    ):
        t = TransitionItem(src, dst, data or TransitionData())
        self.addItem(t)
        self.transitions.append(t)
        self.refresh_transitions()
        return t

    def remove_items(self, items):
        trans = {t for t in items if isinstance(t, TransitionItem)}
        states = [s for s in items if isinstance(s, StateItem)]
        for s in states:
            trans.update(s.transitions)
        for t in trans:
            t.detach()
            self.transitions.remove(t)
            self.removeItem(t)
        for s in states:
            self.states.remove(s)
            self.removeItem(s)
            if s is self.initial:
                self.initial = None
        if self.initial is None and self.states:
            self.set_initial(self.states[0])
        self.refresh_transitions()

    def set_initial(self, item: StateItem | None):
        if self.initial is not None:
            self.initial.is_initial = False
            self.initial.update()
        self.initial = item
        if item is not None:
            item.is_initial = True
            item.update()

    def outgoing(self, src):
        return [t for t in self.transitions if t.src is src]

    def move_priority(self, t: TransitionItem, delta: int):
        outs = self.outgoing(t.src)
        i = outs.index(t)
        j = i + delta
        if 0 <= j < len(outs):
            a, b = self.transitions.index(outs[i]), self.transitions.index(outs[j])
            self.transitions[a], self.transitions[b] = (
                self.transitions[b],
                self.transitions[a],
            )
            self.refresh_transitions()
            self.modified.emit()

    def set_priority(self, t: TransitionItem, index: int):
        i = self.outgoing(t.src).index(t)
        while i != index:
            step = 1 if index > i else -1
            self.move_priority(t, step)
            i += step

    def refresh_transitions(self):
        for t in self.transitions:
            t.update_path()

    def refresh_all(self):
        for s in self.states:
            s.refresh()
        self.refresh_transitions()

    def state_at(self, pos):
        return next((i for i in self.items(pos) if isinstance(i, StateItem)), None)

    def unique_state_name(self, base="State"):
        names = {s.data.name for s in self.states}
        i = 1
        while f"{base}{i}" in names:
            i += 1
        return f"{base}{i}"

    def clear_all(self):
        self.clear()
        self.states.clear()
        self.transitions.clear()
        self.initial = None

    # interactive connection --------------------------------------------
    def begin_connection(self, src: StateItem, pos):
        self._conn_src, self._conn_start = src, pos
        self._temp = QtWidgets.QGraphicsPathItem()
        pen = QtGui.QPen(QtGui.QColor(C.PINK), 2, Qt.PenStyle.DashLine)
        self._temp.setPen(pen)
        self._temp.setZValue(10)
        self.addItem(self._temp)
        self.update_connection(pos)

    def update_connection(self, pos):
        start = self._conn_src.mapToScene(self._conn_src.handle_pos())
        path = QtGui.QPainterPath(start)
        dx = max(40.0, abs(pos.x() - start.x()) / 2)
        path.cubicTo(start + QPointF(dx, 0), pos - QPointF(dx * 0.3, 0), pos)
        self._temp.setPath(path)
        target = self.state_at(pos)
        for s in self.states:
            s.set_drop_target(s is target)

    def end_connection(self, pos):
        src, target = self._conn_src, self.state_at(pos)
        self.removeItem(self._temp)
        self._temp, self._conn_src = None, None
        for s in self.states:
            s.set_drop_target(False)
        moved = pos - self._conn_start
        if target is None or (target is src and math.hypot(moved.x(), moved.y()) < 40):
            return
        t = self.add_transition(src, target)
        self.clearSelection()
        t.setSelected(True)
        self.modified.emit()


class StateView(QtWidgets.QGraphicsView):
    context_menu = QtCore.Signal(object, QPointF, QtCore.QPoint)

    def __init__(self, scene):
        super().__init__(scene)
        self.setRenderHints(
            QtGui.QPainter.RenderHint.Antialiasing
            | QtGui.QPainter.RenderHint.TextAntialiasing
        )
        self.setDragMode(QtWidgets.QGraphicsView.DragMode.RubberBandDrag)
        self.setTransformationAnchor(
            QtWidgets.QGraphicsView.ViewportAnchor.AnchorUnderMouse
        )
        self.setViewportUpdateMode(
            QtWidgets.QGraphicsView.ViewportUpdateMode.FullViewportUpdate
        )
        self.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self._pan = None

    def wheelEvent(self, e):
        f = 1.15 ** (e.angleDelta().y() / 120)
        z = self.transform().m11() * f
        if 0.15 < z < 4:
            self.scale(f, f)

    _PAN_BUTTONS = (Qt.MouseButton.RightButton, Qt.MouseButton.MiddleButton)

    def mousePressEvent(self, e):
        if e.button() in self._PAN_BUTTONS:
            self._pan = e.position()
            self._pan_start = e.position()
            self._pan_button = e.button()
            self._pan_moved = False
            return
        super().mousePressEvent(e)

    def mouseMoveEvent(self, e):
        if self._pan is not None:
            if not self._pan_moved:
                if (
                    e.position() - self._pan_start
                ).manhattanLength() < QtWidgets.QApplication.startDragDistance():
                    return
                self._pan_moved = True
                self.viewport().setCursor(Qt.CursorShape.ClosedHandCursor)
            d = e.position() - self._pan
            self._pan = e.position()
            self.horizontalScrollBar().setValue(
                self.horizontalScrollBar().value() - int(d.x())
            )
            self.verticalScrollBar().setValue(
                self.verticalScrollBar().value() - int(d.y())
            )
            return
        super().mouseMoveEvent(e)

    def mouseReleaseEvent(self, e):
        if self._pan is not None and e.button() == self._pan_button:
            moved = self._pan_moved
            self._pan = None
            self.viewport().unsetCursor()
            # A right click without dragging still opens the context menu.
            if not moved and e.button() == Qt.MouseButton.RightButton:
                self._show_context_menu(
                    e.position().toPoint(), e.globalPosition().toPoint()
                )
            return
        super().mouseReleaseEvent(e)

    def contextMenuEvent(self, e):
        # Mouse-triggered menus are handled on right-button release (so right-drag can pan);
        # only keyboard-triggered menus (Menu key) arrive here.
        if e.reason() == QtGui.QContextMenuEvent.Reason.Mouse:
            e.accept()
            return
        self._show_context_menu(e.pos(), e.globalPos())

    def _show_context_menu(self, pos, global_pos):
        item = self.itemAt(pos)
        if item is not None and not item.isSelected():
            self.scene().clearSelection()
            item.setSelected(True)
        self.context_menu.emit(item, self.mapToScene(pos), global_pos)

    def fit_all(self):
        sc = self.scene()
        if not sc.states:
            self.resetTransform()
            self.centerOn(0, 0)
            return
        r = QRectF()
        for it in sc.states + sc.transitions:
            r = r.united(it.sceneBoundingRect())
        self.fitInView(r.adjusted(-80, -80, 80, 80), Qt.AspectRatioMode.KeepAspectRatio)
        if self.transform().m11() > 1.2:
            self.resetTransform()
            self.scale(1.2, 1.2)
            self.centerOn(r.center())


# =============================================================================
# Document (signals + coordination)
# =============================================================================
class Document(QtCore.QObject):
    signals_changed = QtCore.Signal()
    modified = QtCore.Signal()

    def __init__(self):
        super().__init__()
        self.signals: list[SignalDef] = []
        self.scene: StateScene | None = None

    def of_kind(self, kind):
        return [s for s in self.signals if s.kind == kind]

    def known_names(self):
        return {s.name for s in self.signals} | set(BUILTIN_NAMES)

    def names_by_kind(self):
        return {
            k: [s.name for s in self.of_kind(k)]
            for k in ("input", "output", "variable")
        }

    def validate_name(self, name, exclude=None):
        if not IDENT_RE.match(name):
            return "Name must be a valid identifier (letters, digits, _)"
        if name in RESERVED:
            return f"'{name}' is reserved"
        if any(s.name == name and s is not exclude for s in self.signals):
            return f"'{name}' already exists"
        return None

    def add_signal(self, kind) -> SignalDef:
        base = {"input": "input", "output": "output", "variable": "var"}[kind]
        i = 1
        while any(s.name == f"{base}{i}" for s in self.signals):
            i += 1
        sig = SignalDef(f"{base}{i}", kind)
        self.signals.append(sig)
        self._changed()
        return sig

    def remove_signal(self, sig: SignalDef):
        self.signals.remove(sig)
        for st in self.scene.states:
            st.data.assignments.pop(sig.name, None)
        for tr in self.scene.transitions:
            tr.data.actions.pop(sig.name, None)
        self._changed()

    def move_signal(self, sig: SignalDef, delta: int):
        same = self.of_kind(sig.kind)
        j = same.index(sig) + delta
        if 0 <= j < len(same):
            a, b = self.signals.index(sig), self.signals.index(same[j])
            self.signals[a], self.signals[b] = self.signals[b], self.signals[a]
            self._changed()

    def rename_signal(self, sig: SignalDef, new: str):
        old = sig.name
        sig.name = new
        rx = re.compile(rf"(?<![\w.]){re.escape(old)}\b")

        def fix(assigns: dict):
            if old in assigns:
                assigns[new] = assigns.pop(old)
            for a in assigns.values():
                a.expr = rx.sub(new, a.expr)

        for st in self.scene.states:
            fix(st.data.assignments)
        for tr in self.scene.transitions:
            fix(tr.data.actions)
            tr.data.cond = rx.sub(new, tr.data.cond)
        self._changed()

    def retype_signal(self, sig: SignalDef, t: str, size: int):
        sig.type, sig.size = t, max(1, size)
        sig.default = coerce_value(sig.default, t, sig.size)
        for st in self.scene.states:
            a = st.data.assignments.get(sig.name)
            if a:
                a.value = coerce_value(a.value, t, sig.size)
        for tr in self.scene.transitions:
            a = tr.data.actions.get(sig.name)
            if a:
                a.value = coerce_value(a.value, t, sig.size)
        self._changed()

    def _changed(self):
        if self.scene:
            self.scene.refresh_all()
        self.signals_changed.emit()
        self.modified.emit()


# =============================================================================
# Panels
# =============================================================================
class SignalTable(QtWidgets.QWidget):
    COLS = ["Name", "Type", "Size", "Default", "Description"]

    def __init__(self, doc: Document, kind: str):
        super().__init__()
        self.doc, self.kind = doc, kind
        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(6, 8, 6, 6)
        bar = QtWidgets.QHBoxLayout()
        for text, tip, fn in [
            ("＋ Add", f"Add {kind}", self._add),
            ("－ Remove", "Remove selected", self._remove),
            ("▲", "Move up", lambda: self._move(-1)),
            ("▼", "Move down", lambda: self._move(1)),
        ]:
            b = QtWidgets.QPushButton(text)
            b.setToolTip(tip)
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            b.clicked.connect(fn)
            if text.startswith("＋"):
                b.setObjectName("primary")
            bar.addWidget(b)
        bar.addStretch()
        v.addLayout(bar)
        self.table = QtWidgets.QTableWidget(0, len(self.COLS))
        self.table.setHorizontalHeaderLabels(self.COLS)
        hh = self.table.horizontalHeader()
        hh.setSectionResizeMode(QtWidgets.QHeaderView.ResizeMode.Interactive)
        hh.resizeSection(0, 130)
        hh.resizeSection(1, 125)
        hh.resizeSection(2, 46)
        hh.setSectionResizeMode(3, QtWidgets.QHeaderView.ResizeMode.Stretch)
        hh.resizeSection(4, 90)
        hh.setMinimumSectionSize(40)
        self.table.verticalHeader().hide()
        self.table.setAlternatingRowColors(True)
        self.table.setShowGrid(False)
        self.table.setSelectionMode(
            QtWidgets.QAbstractItemView.SelectionMode.NoSelection
        )
        self.table.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.table.setVerticalScrollMode(
            QtWidgets.QAbstractItemView.ScrollMode.ScrollPerPixel
        )
        v.addWidget(self.table)
        self._pending = False
        self._offset = 0
        self._rows: list[SignalDef] = []
        doc.signals_changed.connect(self.schedule_rebuild)

    def schedule_rebuild(self):
        if not self._pending:
            self._pending = True
            QtCore.QTimer.singleShot(0, self.rebuild)

    def rebuild(self):
        self._pending = False
        self._rows = self.doc.of_kind(self.kind)
        locked = LOCKED_SIGNALS.get(self.kind, [])
        self._offset = len(locked)
        self.table.clearContents()
        self.table.setRowCount(self._offset + len(self._rows))
        for r, row in enumerate(locked):
            self._build_locked_row(r, *row)
        for r, sig in enumerate(self._rows, start=self._offset):
            name = QtWidgets.QLineEdit(sig.name)
            name.setStyleSheet(f"color: {KIND_COLOR[self.kind]};")
            name.editingFinished.connect(lambda sig=sig, w=name: self._rename(sig, w))
            self.table.setCellWidget(r, 0, name)

            tcombo = ComboBox()
            tcombo.addItems(SIGNAL_TYPES)
            tcombo.setCurrentText(sig.type)
            tcombo.currentTextChanged.connect(
                lambda t, sig=sig: self.doc.retype_signal(sig, t, sig.size)
            )
            self.table.setCellWidget(r, 1, tcombo)

            size = SpinBox()
            if sig.type in SIZED_TYPES:
                size.setRange(1, 10000)
                size.setValue(sig.size)
            else:
                size.setRange(0, 0)
                size.setSpecialValueText("—")
            size.setKeyboardTracking(False)
            size.setEnabled(sig.type in SIZED_TYPES)
            size.valueChanged.connect(
                lambda n, sig=sig: (
                    n != sig.size and self.doc.retype_signal(sig, sig.type, n)
                )
            )
            self.table.setCellWidget(r, 2, size)

            ve = ValueEditor(sig.type, sig.size, sig.default)
            ve.valueChanged.connect(
                lambda sig=sig, ve=ve: (
                    setattr(sig, "default", ve.value()),
                    self.doc.modified.emit(),
                )
            )
            self.table.setCellWidget(r, 3, ve)

            desc = QtWidgets.QLineEdit(sig.description)
            desc.setPlaceholderText("—")
            desc.textChanged.connect(
                lambda s, sig=sig: (
                    setattr(sig, "description", s),
                    self.doc.modified.emit(),
                )
            )
            self.table.setCellWidget(r, 4, desc)
            self.table.setRowHeight(r, max(34, ve.sizeHint().height() + 8))

    def _build_locked_row(self, r, name, typ, default, desc):
        tip = f"{name}: {BUILTIN_NAMES.get(name, 'built-in')}. Read-only; usable in expressions."
        cells = [
            (name, f"color: {KIND_COLOR[self.kind]}; font-style: italic;", None),
            (typ, f"color: {C.COMMENT};", None),
            ("—", f"color: {C.COMMENT};", None),
            (default, f"color: {C.COMMENT};", mono_font(9)),
            (desc, f"color: {C.COMMENT}; font-style: italic;", None),
        ]
        for c, (text, style, font) in enumerate(cells):
            lab = QtWidgets.QLabel(text)
            lab.setStyleSheet(style + " padding-left: 6px;")
            lab.setToolTip(tip)
            if font is not None:
                lab.setFont(font)
            self.table.setCellWidget(r, c, lab)
        self.table.setRowHeight(r, 34)

    def _rename(self, sig, w: QtWidgets.QLineEdit):
        new = w.text().strip()
        if new == sig.name:
            return
        err = self.doc.validate_name(new, exclude=sig)
        if err:
            set_invalid(w, True)
            QtWidgets.QToolTip.showText(
                w.mapToGlobal(QtCore.QPoint(0, w.height())), err, w
            )
            w.setText(sig.name)
            QtCore.QTimer.singleShot(1500, lambda: set_invalid(w, False))
            return
        self.doc.rename_signal(sig, new)

    def _focused_row(self):
        fw = QtWidgets.QApplication.focusWidget()
        for r in range(self.table.rowCount()):
            for c in range(self.table.columnCount()):
                cw = self.table.cellWidget(r, c)
                if (
                    cw is not None
                    and fw is not None
                    and (cw is fw or cw.isAncestorOf(fw))
                ):
                    return r - self._offset  # negative for locked rows
        return -1

    def _add(self):
        self.doc.add_signal(self.kind)
        self.rebuild()
        r = self.table.rowCount() - 1
        w = self.table.cellWidget(r, 0)
        self.table.scrollToBottom()
        w.setFocus()
        w.selectAll()

    def _remove(self):
        r = self._focused_row()
        if r < 0:
            if not self._rows:
                return
            r = len(self._rows) - 1
        self.doc.remove_signal(self._rows[r])

    def _move(self, d):
        r = self._focused_row()
        if 0 <= r < len(self._rows):
            self.doc.move_signal(self._rows[r], d)


class SignalsPanel(QtWidgets.QTabWidget):
    def __init__(self, doc: Document):
        super().__init__()
        self.doc = doc
        self.tables = {}
        for kind, title in (
            ("input", "Inputs"),
            ("output", "Outputs"),
            ("variable", "Variables"),
        ):
            t = SignalTable(doc, kind)
            self.tables[kind] = t
            self.addTab(t, title)
        doc.signals_changed.connect(self._update_titles)

    def _update_titles(self):
        for i, kind in enumerate(("input", "output", "variable")):
            n = len(self.doc.of_kind(kind))
            self.setTabText(
                i,
                f"{('Inputs', 'Outputs', 'Variables')[i]}  {n}"
                if n
                else ("Inputs", "Outputs", "Variables")[i],
            )


class StatePanel(QtWidgets.QWidget):
    def __init__(self, main: "MainWindow"):
        super().__init__()
        self.main, self.item = main, None
        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(10, 10, 10, 10)
        v.setSpacing(8)
        v.addWidget(heading("State"))
        self.name = QtWidgets.QLineEdit()
        f = self.name.font()
        f.setPointSizeF(12)
        f.setBold(True)
        self.name.setFont(f)
        self.name.editingFinished.connect(self._rename)
        v.addWidget(self.name)
        self.initial = QtWidgets.QCheckBox("Initial state")
        self.initial.toggled.connect(self._initial)
        v.addWidget(self.initial)
        self.desc = QtWidgets.QLineEdit()
        self.desc.setPlaceholderText("Description (optional)")
        self.desc.textChanged.connect(self._desc)
        v.addWidget(self.desc)

        self.groups = {}
        for kind, title in (
            ("output", "Outputs set on entry"),
            ("variable", "Variables set on entry"),
        ):
            g = QtWidgets.QGroupBox(title)
            g.setSizePolicy(
                QtWidgets.QSizePolicy.Policy.Preferred,
                QtWidgets.QSizePolicy.Policy.Maximum,
            )
            gl = QtWidgets.QVBoxLayout(g)
            gl.setAlignment(Qt.AlignmentFlag.AlignTop)
            tbl = AssignmentTable()
            tbl.changed.connect(self._assign_changed)
            empty = muted(f"No {kind}s defined yet — add them in the Signals panel.")
            gl.addWidget(tbl)
            gl.addWidget(empty)
            self.groups[kind] = (tbl, empty)
            v.addWidget(g)
        v.addWidget(
            muted(
                "Unchecked outputs keep their previous value. "
                "Expressions may use inputs, variables, t, time_in_state and context_time."
            )
        )
        v.addStretch()

    def bind(self, item: StateItem):
        self.item = item
        for w in (self.name, self.initial, self.desc):
            w.blockSignals(True)
        self.name.setText(item.data.name)
        set_invalid(self.name, False)
        self.initial.setChecked(item.is_initial)
        self.desc.setText(item.data.description)
        for w in (self.name, self.initial, self.desc):
            w.blockSignals(False)
        known = self.main.doc.known_names()
        for kind, (tbl, empty) in self.groups.items():
            sigs = self.main.doc.of_kind(kind)
            tbl.setVisible(bool(sigs))
            empty.setVisible(not sigs)
            tbl.load(sigs, item.data.assignments, known)

    def _rename(self):
        if self.item and self.name.text().strip() != self.item.data.name:
            if not self.main.rename_state(self.item, self.name.text().strip()):
                set_invalid(self.name, True)
                self.name.setText(self.item.data.name)
            else:
                set_invalid(self.name, False)

    def _initial(self, on):
        if self.item:
            self.main.scene.set_initial(self.item if on else None)
            self.main.set_dirty()

    def _desc(self, s):
        if self.item:
            self.item.data.description = s
            self.main.set_dirty()

    def _assign_changed(self):
        if self.item:
            self.item.refresh()
            self.main.set_dirty()


class TransitionPanel(QtWidgets.QWidget):
    def __init__(self, main: "MainWindow"):
        super().__init__()
        self.main, self.item = main, None
        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(10, 10, 10, 10)
        v.setSpacing(8)
        v.addWidget(heading("Transition"))
        self.route = QtWidgets.QLabel()
        f = self.route.font()
        f.setPointSizeF(12)
        f.setBold(True)
        self.route.setFont(f)
        v.addWidget(self.route)
        self.prio = muted("")
        v.addWidget(self.prio)
        v.addWidget(heading("Condition"))
        self.cond = QtWidgets.QLabel()
        self.cond.setObjectName("codebox")
        self.cond.setFont(mono_font(10))
        self.cond.setWordWrap(True)
        self.cond.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        v.addWidget(self.cond)
        self.extra = QtWidgets.QLabel()
        self.extra.setWordWrap(True)
        self.extra.setFont(mono_font(9))
        v.addWidget(self.extra)
        row = QtWidgets.QHBoxLayout()
        edit = QtWidgets.QPushButton("Edit transition…")
        edit.setObjectName("primary")
        edit.clicked.connect(lambda: self.item and self.main.edit_transition(self.item))
        up = QtWidgets.QPushButton("▲ Priority")
        up.clicked.connect(lambda: self._prio(-1))
        dn = QtWidgets.QPushButton("▼ Priority")
        dn.clicked.connect(lambda: self._prio(1))
        for b in (edit, up, dn):
            row.addWidget(b)
        v.addLayout(row)
        v.addWidget(
            muted(
                "Tip: double-click the arrow on the canvas to edit. "
                "Outgoing transitions are checked in priority order; the first true condition fires."
            )
        )
        v.addStretch()

    def bind(self, item: TransitionItem):
        self.item = item
        d = item.data
        self.route.setText(
            f'<span style="color:{C.FG}">{item.src.data.name}</span> '
            f'<span style="color:{C.PURPLE}">→</span> '
            f'<span style="color:{C.FG}">{item.dst.data.name}</span>'
        )
        outs = self.main.scene.outgoing(item.src)
        self.prio.setText(f"Priority {outs.index(item) + 1} of {len(outs)} outgoing")
        self.cond.setText(d.cond if d.cond.strip() else "always (no condition)")
        self.cond.setStyleSheet(f"color: {C.FG if d.cond.strip() else C.COMMENT};")
        lines = []
        if d.event.strip():
            lines.append(f'<span style="color:{C.COMMENT}">event</span> {d.event}')
        for n, a in d.actions.items():
            val = (
                a.expr
                if a.mode == "expr"
                else value_to_expr(
                    next(
                        (s.type for s in self.main.doc.signals if s.name == n), "custom"
                    ),
                    a.value,
                )
            )
            lines.append(f'<span style="color:{C.ORANGE}">{n}</span> = {val}')
        if d.description:
            lines.append(f'<span style="color:{C.COMMENT}"># {d.description}</span>')
        self.extra.setText("<br>".join(lines))
        self.extra.setVisible(bool(lines))

    def _prio(self, d):
        if self.item:
            self.main.scene.move_priority(self.item, d)
            self.bind(self.item)


class Inspector(QtWidgets.QScrollArea):
    def __init__(self, main):
        super().__init__()
        self.setWidgetResizable(True)
        self.stack = QtWidgets.QStackedWidget()
        empty = QtWidgets.QWidget()
        el = QtWidgets.QVBoxLayout(empty)
        el.setContentsMargins(16, 20, 16, 16)
        el.addWidget(heading("Inspector"))
        el.addWidget(
            muted(
                "Select a state or transition on the canvas.\n\n"
                "•  A / right-click — add state\n"
                "•  drag the purple dot — connect states\n"
                "•  double-click state — rename\n"
                "•  double-click arrow — edit condition\n"
                "•  wheel — zoom,  right-drag — pan\n"
                "•  F — fit view,  Del — delete"
            )
        )
        el.addStretch()
        self.state = StatePanel(main)
        self.trans = TransitionPanel(main)
        for w in (empty, self.state, self.trans):
            self.stack.addWidget(w)
        self.setWidget(self.stack)

    def show_item(self, item):
        if isinstance(item, StateItem):
            self.state.bind(item)
            self.stack.setCurrentWidget(self.state)
        elif isinstance(item, TransitionItem):
            self.trans.bind(item)
            self.stack.setCurrentWidget(self.trans)
        else:
            self.stack.setCurrentIndex(0)


# =============================================================================
# Live view: follows a running simulation through the values JSON that
# DrakeMap's drake_probe.py writes (run_debug(...), i.e. `--debug` mode).
# =============================================================================
FSM_SYSTEM_TYPE = "ScxmlStateMachine"
FSM_EXTRA_PORTS = ("active_state", "active_state_index", "events")


def probe_cache_dir() -> Path:
    """Same location as drake_probe.cache_dir()."""
    base = os.environ.get("XDG_CACHE_HOME") or str(Path.home() / ".cache")
    return Path(base) / "drake_diagram_viewer"


def newest_values_file() -> Path | None:
    d = probe_cache_dir()
    try:
        files = [f for f in d.glob("*.values.json") if f.is_file()]
    except OSError:
        return None
    return max(files, key=lambda f: f.stat().st_mtime, default=None)


def scxml_state_order(path) -> list[str]:
    """State ids in document order = the index used by active_state_index."""
    root = ET.parse(path).getroot()
    return [c.get("id") for c in root if _local(c.tag) in ("state", "final")]


def format_probe_value(d: dict, sig: SignalDef | None = None) -> str:
    """Human-readable text for one port summary written by drake_probe."""
    k = d.get("kind")
    t = sig.type if sig else None

    def num(x):
        if t in ("bool", "list[bool]"):
            return "True" if x > 0.5 else "False"
        if t in ("int", "list[int]"):
            return str(int(round(x)))
        return f"{x:.6g}"

    if k == "scalar":
        return num(d["value"])
    if k == "array":
        vals = d.get("values", [])
        if t in ("bool", "int", "float") and len(vals) == 1:
            return num(vals[0])
        txt = ", ".join(num(x) for x in vals) + (", …" if d.get("truncated") else "")
        return f"[{txt}]"
    if k == "pose":
        p = ", ".join(f"{x:.4g}" for x in d["p"])
        r = ", ".join(f"{math.degrees(x):.4g}" for x in d["rpy"])
        return f"p[{p}] rpy[{r}]°"
    if k == "rotation":
        return "rpy[" + ", ".join(f"{math.degrees(x):.4g}" for x in d["rpy"]) + "]°"
    if k == "unconnected":
        return "unconnected" + (
            f" (default {value_display(sig.type, sig.default)})" if sig else ""
        )
    if k == "list":
        return f"list of {d.get('n', '?')}"
    if k == "error":
        return "error: " + d.get("msg", "")
    if k == "skipped":
        return "skipped"
    return d.get("info") or f"<{d.get('type', k)}>"


class LivePanel(QtWidgets.QWidget):
    POLL_MS = 200
    HISTORY = 200

    def __init__(self, main: "MainWindow"):
        super().__init__()
        self.main = main
        self.explicit_path: Path | None = None  # None = newest file in the cache dir
        self.path: Path | None = None
        self._mtime = None
        self._snap: dict | None = None
        self._order_cache = (None, None, [])  # (path, mtime, names)
        self.reset()

        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(12, 12, 12, 12)
        lay.setSpacing(8)
        lay.addWidget(heading("Live simulation"))

        frow = QtWidgets.QHBoxLayout()
        self.file_label = muted("")
        self.file_label.setWordWrap(True)
        frow.addWidget(self.file_label, 1)
        b = QtWidgets.QPushButton("Choose…")
        b.clicked.connect(self._choose)
        frow.addWidget(b)
        b = QtWidgets.QPushButton("Auto")
        b.setToolTip("Use the most recently written *.values.json in the cache directory")
        b.clicked.connect(self._auto)
        frow.addWidget(b)
        lay.addLayout(frow)

        form = QtWidgets.QFormLayout()
        form.setLabelAlignment(Qt.AlignmentFlag.AlignRight)
        self.system = QtWidgets.QComboBox()
        self.system.setToolTip(f"{FSM_SYSTEM_TYPE} systems found in the snapshot")
        self.system.currentIndexChanged.connect(lambda *_: self._process(force=True))
        form.addRow("System", self.system)
        self.l_time = QtWidgets.QLabel("—")
        self.l_age = QtWidgets.QLabel("—")
        self.l_state = QtWidgets.QLabel("—")
        self.l_state.setStyleSheet(f"color:{C.YELLOW}; font-weight:bold; font-size:12pt;")
        self.l_in_state = QtWidgets.QLabel("—")
        form.addRow("Sim time", self.l_time)
        form.addRow("Updated", self.l_age)
        form.addRow("Active state", self.l_state)
        form.addRow("In state for", self.l_in_state)
        lay.addLayout(form)

        self.follow = QtWidgets.QCheckBox("Follow the active state on the canvas")
        self.follow.setChecked(True)
        lay.addWidget(self.follow)

        self.warn = QtWidgets.QLabel()
        self.warn.setWordWrap(True)
        self.warn.setStyleSheet(f"color:{C.ORANGE};")
        self.warn.hide()
        lay.addWidget(self.warn)

        self.tables = {}
        for kind, title in (("in", "Inputs"), ("out", "Outputs")):
            lay.addWidget(heading(title))
            tw = QtWidgets.QTableWidget(0, 2)
            tw.horizontalHeader().hide()
            tw.verticalHeader().hide()
            tw.horizontalHeader().setSectionResizeMode(
                0, QtWidgets.QHeaderView.ResizeMode.ResizeToContents
            )
            tw.horizontalHeader().setStretchLastSection(True)
            tw.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
            tw.setSelectionMode(QtWidgets.QAbstractItemView.SelectionMode.NoSelection)
            tw.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            tw.setAlternatingRowColors(True)
            tw.setShowGrid(False)
            tw.setFont(mono_font(9))
            lay.addWidget(tw, 1)
            self.tables[kind] = tw

        lay.addWidget(heading("History"))
        self.history = QtWidgets.QListWidget()
        self.history.setFont(mono_font(9))
        lay.addWidget(self.history, 1)
        lay.addWidget(
            muted(
                "Fed by DrakeMap's drake_probe.run_debug(). Pass a smaller "
                "period=… there for faster updates. Variables are not ports, "
                "so they are not shown."
            )
        )

        self.timer = QtCore.QTimer(self)
        self.timer.setInterval(self.POLL_MS)
        self.timer.timeout.connect(self._poll)

    # ------------------------------------------------------------------ control
    def start(self):
        self._mtime = None
        self._poll()
        self.timer.start()

    def stop(self):
        self.timer.stop()
        self.reset()

    def reset(self):
        """Forget the run (new file loaded / live view off)."""
        self._last_state = None
        self._last_time = None
        self._state_since = None
        if hasattr(self, "history"):
            self.history.clear()
        if hasattr(self.main, "scene"):
            self.main.set_active_state(None)
            for t in self.main.scene.transitions:
                t.set_live(False)

    def _choose(self):
        start = str(self.path.parent if self.path else probe_cache_dir())
        path, _ = QtWidgets.QFileDialog.getOpenFileName(
            self, "Probe values file", start, "Probe values (*.values.json *.json)"
        )
        if path:
            self.explicit_path = Path(path)
            self._mtime = None
            self.reset()
            self._poll()

    def _auto(self):
        self.explicit_path = None
        self._mtime = None
        self.reset()
        self._poll()

    # ------------------------------------------------------------------ polling
    def _poll(self):
        path = self.explicit_path or newest_values_file()
        if path != self.path:
            self.path, self._mtime = path, None
            self.reset()
        if path is None:
            self.file_label.setText(
                f"Waiting for {probe_cache_dir()}/*.values.json …\n"
                "Run your simulation with drake_probe.run_debug()."
            )
        else:
            self.file_label.setText(str(path) + ("" if self.explicit_path else "  (auto)"))
        if self._snap is not None:
            age = time.time() - self._snap.get("wall_time", time.time())
            self.l_age.setText(
                f"{age:.1f} s ago" if age < 60 else f"{age / 60:.0f} min ago (stale)"
            )
        if path is None:
            return
        try:
            mtime = path.stat().st_mtime_ns
        except OSError:
            return
        if mtime == self._mtime:
            return
        try:
            snap = json.loads(path.read_text())
        except (OSError, ValueError):
            return  # being replaced; try again next tick
        self._mtime = mtime
        self._snap = snap
        self._process()

    def _state_order(self) -> tuple[list[str], str]:
        """Names indexed by active_state_index, plus a warning (or '')."""
        main = self.main
        scene_names = [s.data.name for s in main.scene.states]
        if main.path is None:
            return scene_names, "Unsaved machine: state order may not match the simulation."
        try:
            mt = main.path.stat().st_mtime_ns
            if self._order_cache[:2] != (main.path, mt):
                self._order_cache = (main.path, mt, scxml_state_order(main.path))
            names = self._order_cache[2]
        except (OSError, ET.ParseError):
            return scene_names, "Could not read the saved file; using canvas order."
        warn = "Unsaved changes: the simulation runs the saved file." if main.dirty else ""
        return names, warn

    def _update_systems(self, systems: dict):
        keys = [k for k, v in systems.items() if v.get("type") == FSM_SYSTEM_TYPE]
        current = [self.system.itemText(i) for i in range(self.system.count())]
        if keys == current:
            return
        prev = self.system.currentText()
        sig_names = {s.name for s in self.main.doc.signals}

        def score(k):
            v = systems[k]
            return len(sig_names & (set(v.get("inputs", {})) | set(v.get("outputs", {}))))

        self.system.blockSignals(True)
        self.system.clear()
        self.system.addItems(keys)
        if prev in keys:
            self.system.setCurrentText(prev)
        elif keys:
            self.system.setCurrentText(max(keys, key=score))
        self.system.blockSignals(False)

    def _process(self, force=False):
        snap = self._snap
        if snap is None:
            return
        systems = snap.get("systems", {})
        self._update_systems(systems)
        key = self.system.currentText()
        warnings = []
        t = float(snap.get("sim_time", 0.0))
        self.l_time.setText(f"{t:.3f} s")
        if self._last_time is not None and t < self._last_time - 1e-9:
            self.reset()  # simulation restarted
            self.history.addItem("— restarted —")
        self._last_time = t

        sysd = systems.get(key)
        if sysd is None:
            self.warn.setText(f"No {FSM_SYSTEM_TYPE} system in this snapshot.")
            self.warn.show()
            return

        names, w = self._state_order()
        if w:
            warnings.append(w)
        idx_d = sysd.get("outputs", {}).get("active_state_index", {})
        vals = idx_d.get("values") or ([idx_d["value"]] if "value" in idx_d else [])
        name = None
        if not vals:
            warnings.append("active_state_index is missing from the snapshot.")
        else:
            idx = int(round(vals[0]))
            if 0 <= idx < len(names):
                name = names[idx]
            else:
                warnings.append(f"State index {idx} is out of range for this machine.")
        by_name = {s.data.name: s for s in self.main.scene.states}
        if name is not None and name not in by_name:
            warnings.append(f"State '{name}' is not on the canvas (renamed?).")

        if name != self._last_state:
            for tr in self.main.scene.transitions:
                tr.set_live(
                    tr.src.data.name == self._last_state and tr.dst.data.name == name
                )
            self._state_since = t
            if name is not None:
                self.history.insertItem(0, f"{t:10.3f} s  →  {name}")
                while self.history.count() > self.HISTORY:
                    self.history.takeItem(self.history.count() - 1)
            self._last_state = name
        self.main.set_active_state(name)
        self.l_state.setText(name or "—")
        self.l_in_state.setText(
            f"≥ {t - self._state_since:.3f} s" if self._state_since is not None else "—"
        )
        if name in by_name and self.follow.isChecked():
            self.main.view.ensureVisible(by_name[name], 60, 60)

        sigs = {s.name: s for s in self.main.doc.signals}
        for kind, which in (("in", "inputs"), ("out", "outputs")):
            ports = [
                (n, d) for n, d in sysd.get(which, {}).items() if n not in FSM_EXTRA_PORTS
            ]
            tw = self.tables[kind]
            tw.setRowCount(len(ports))
            for r, (n, d) in enumerate(ports):
                sig = sigs.get(n)
                a = QtWidgets.QTableWidgetItem(n)
                a.setForeground(
                    QtGui.QColor(KIND_COLOR.get(sig.kind, C.FG) if sig else C.COMMENT)
                )
                b = QtWidgets.QTableWidgetItem(format_probe_value(d, sig))
                b.setToolTip(b.text())
                if d.get("kind") in ("unconnected", "skipped"):
                    b.setForeground(QtGui.QColor(C.COMMENT))
                elif d.get("kind") == "error":
                    b.setForeground(QtGui.QColor(C.RED))
                tw.setItem(r, 0, a)
                tw.setItem(r, 1, b)

        self.warn.setText("\n".join(warnings))
        self.warn.setVisible(bool(warnings))


# =============================================================================
# Transition dialog
# =============================================================================
class TransitionDialog(QtWidgets.QDialog):
    def __init__(self, main: "MainWindow", item: TransitionItem):
        super().__init__(main)
        self.main, self.item = main, item
        doc = main.doc
        self.known = doc.known_names()
        self.setWindowTitle(f"Transition  {item.src.data.name} → {item.dst.data.name}")
        self.resize(820, 600)
        self._actions = copy.deepcopy(item.data.actions)

        root = QtWidgets.QVBoxLayout(self)
        root.setContentsMargins(16, 14, 16, 14)
        root.setSpacing(10)
        title = QtWidgets.QLabel(
            f'<span style="color:{C.FG}">{item.src.data.name}</span>  '
            f'<span style="color:{C.PURPLE}">→</span>  '
            f'<span style="color:{C.FG}">{item.dst.data.name}</span>'
        )
        f = title.font()
        f.setPointSizeF(14)
        f.setBold(True)
        title.setFont(f)
        root.addWidget(title)

        body = QtWidgets.QHBoxLayout()
        left = QtWidgets.QVBoxLayout()
        left.setSpacing(6)

        left.addWidget(heading("Condition"))
        self.cond = QtWidgets.QPlainTextEdit(item.data.cond)
        self.cond.setFont(mono_font(11))
        self.cond.setPlaceholderText(
            "Python expression, e.g.  gripper_closed and time_in_state > 0.5\n"
            "Leave empty to always transition."
        )
        self.cond.setMaximumHeight(120)
        self.hl = ExprHighlighter(self.cond.document(), doc.names_by_kind())
        self.cond.textChanged.connect(self._validate)
        left.addWidget(self.cond)

        chips = QtWidgets.QHBoxLayout()
        chips.setSpacing(4)
        for op in [
            "and",
            "or",
            "not",
            "==",
            "!=",
            ">",
            "<",
            ">=",
            "<=",
            "abs()",
            "all()",
            "any()",
        ]:
            b = QtWidgets.QPushButton(op)
            b.setObjectName("chip")
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            b.clicked.connect(lambda _=False, op=op: self._insert(op))
            chips.addWidget(b)
        chips.addStretch()
        left.addLayout(chips)
        self.status = QtWidgets.QLabel()
        left.addWidget(self.status)

        form = QtWidgets.QFormLayout()
        form.setLabelAlignment(Qt.AlignmentFlag.AlignLeft)
        self.event = QtWidgets.QLineEdit(item.data.event)
        self.event.setPlaceholderText("optional event name")
        self.desc = QtWidgets.QLineEdit(item.data.description)
        self.desc.setPlaceholderText("optional")
        outs = main.scene.outgoing(item.src)
        self.prio = SpinBox()
        self.prio.setRange(1, len(outs))
        self.prio.setValue(outs.index(item) + 1)
        self.prio.setToolTip(
            "Outgoing transitions are evaluated in priority order (1 first)"
        )
        form.addRow("Event", self.event)
        form.addRow("Description", self.desc)
        form.addRow("Priority", self.prio)
        left.addLayout(form)

        left.addWidget(heading("Variable updates on transition"))
        vars_ = doc.of_kind("variable")
        if vars_:
            self.actions = AssignmentTable()
            self.actions.load(vars_, self._actions, self.known)
            left.addWidget(self.actions)
        else:
            left.addWidget(muted("No variables defined."))
        left.addStretch()
        body.addLayout(left, 3)

        right = QtWidgets.QVBoxLayout()
        right.addWidget(heading("Insert"))
        self.names = QtWidgets.QListWidget()
        self.names.setFont(mono_font(9.5))
        self.names.setToolTip("Double-click to insert at the cursor")
        for kind in ("input", "variable", "output"):
            for s in doc.of_kind(kind):
                it = QtWidgets.QListWidgetItem(f"{s.name}")
                it.setData(Qt.ItemDataRole.UserRole, s.name)
                it.setForeground(QtGui.QColor(KIND_COLOR[kind]))
                it.setToolTip(
                    f"{kind} · {type_label(s.type, s.size)}"
                    + (f"\n{s.description}" if s.description else "")
                )
                self.names.addItem(it)
        for n, d in BUILTIN_NAMES.items():
            it = QtWidgets.QListWidgetItem(n)
            it.setData(Qt.ItemDataRole.UserRole, n)
            it.setForeground(QtGui.QColor(C.GREEN))
            it.setToolTip(d)
            self.names.addItem(it)
        self.names.itemDoubleClicked.connect(
            lambda it: self._insert(it.data(Qt.ItemDataRole.UserRole))
        )
        right.addWidget(self.names)
        legend = QtWidgets.QLabel(
            f'<span style="color:{C.CYAN}">■</span> input  '
            f'<span style="color:{C.ORANGE}">■</span> variable  '
            f'<span style="color:{C.GREEN}">■</span> output / builtin'
        )
        legend.setStyleSheet("font-size: 8pt;")
        right.addWidget(legend)
        body.addLayout(right, 1)
        root.addLayout(body)

        btns = QtWidgets.QDialogButtonBox()
        cancel = btns.addButton(
            "Cancel", QtWidgets.QDialogButtonBox.ButtonRole.RejectRole
        )
        ok = btns.addButton("Apply", QtWidgets.QDialogButtonBox.ButtonRole.AcceptRole)
        ok.setObjectName("primary")
        ok.setDefault(True)
        cancel.setAutoDefault(False)
        btns.accepted.connect(self.accept)
        btns.rejected.connect(self.reject)
        root.addWidget(btns)
        QtGui.QShortcut(QtGui.QKeySequence("Ctrl+Return"), self, activated=self.accept)
        self._validate()
        self.cond.setFocus()
        self.cond.moveCursor(QtGui.QTextCursor.MoveOperation.End)

    def _insert(self, text):
        cur = self.cond.textCursor()
        before = self.cond.toPlainText()[: cur.position()]
        pad = " " if before and not before.endswith((" ", "(", "[")) else ""
        if text.endswith("()"):
            cur.insertText(pad + text)
            cur.movePosition(QtGui.QTextCursor.MoveOperation.Left)
        else:
            cur.insertText(pad + text + " ")
        self.cond.setTextCursor(cur)
        self.cond.setFocus()

    def _validate(self):
        text = normalize_expr(self.cond.toPlainText())
        ok, msg = check_expr(text, self.known)
        if not text:
            self.status.setText(
                f'<span style="color:{C.COMMENT}">○ Empty — transition fires on the first step in the source state</span>'
            )
        elif ok:
            self.status.setText(f'<span style="color:{C.GREEN}">✓ {msg}</span>')
        else:
            self.status.setText(f'<span style="color:{C.RED}">✗ {msg}</span>')
        set_invalid(self.cond, not ok)
        return ok

    def accept(self):
        if not self._validate():
            r = QtWidgets.QMessageBox.question(
                self, "Invalid condition", "The condition is not valid. Save it anyway?"
            )
            if r != QtWidgets.QMessageBox.StandardButton.Yes:
                return
        d = self.item.data
        d.cond = normalize_expr(self.cond.toPlainText())
        d.event = self.event.text().strip()
        d.description = self.desc.text().strip()
        d.actions = self._actions
        self.main.scene.set_priority(self.item, self.prio.value() - 1)
        self.main.scene.refresh_transitions()
        super().accept()


# =============================================================================
# Main window
# =============================================================================
class MainWindow(QtWidgets.QMainWindow):
    def __init__(self):
        super().__init__()
        self.path: Path | None = None
        self.dirty = False
        self._loading = False
        self.doc = Document()
        self.scene = StateScene(self.doc)
        self.doc.scene = self.scene
        self.view = StateView(self.scene)
        self.setCentralWidget(self.view)

        self.signals_panel = SignalsPanel(self.doc)
        self.inspector = Inspector(self)
        self.live = LivePanel(self)
        live_scroll = QtWidgets.QScrollArea()
        live_scroll.setWidgetResizable(True)
        live_scroll.setWidget(self.live)
        for title, w, area in (
            ("Signals", self.signals_panel, Qt.DockWidgetArea.LeftDockWidgetArea),
            ("Inspector", self.inspector, Qt.DockWidgetArea.RightDockWidgetArea),
            ("Live", live_scroll, Qt.DockWidgetArea.RightDockWidgetArea),
        ):
            dock = QtWidgets.QDockWidget(title)
            dock.setWidget(w)
            dock.setFeatures(
                QtWidgets.QDockWidget.DockWidgetFeature.DockWidgetMovable
                | QtWidgets.QDockWidget.DockWidgetFeature.DockWidgetFloatable
                | QtWidgets.QDockWidget.DockWidgetFeature.DockWidgetClosable
            )
            dock.setObjectName(f"dock_{title.lower()}")
            self.addDockWidget(area, dock)
            setattr(self, f"dock_{title.lower()}", dock)
        self.resizeDocks(
            [self.dock_signals, self.dock_inspector],
            [620, 470],
            Qt.Orientation.Horizontal,
        )
        self.tabifyDockWidget(self.dock_inspector, self.dock_live)
        self.dock_live.hide()

        self.scene.modified.connect(self.set_dirty)
        self.doc.modified.connect(self.set_dirty)
        self.doc.signals_changed.connect(
            lambda: QtCore.QTimer.singleShot(0, self._rebind)
        )
        self.scene.selectionChanged.connect(self._selection_changed)
        self.scene.rename_requested.connect(self.prompt_rename)
        self.scene.edit_transition_requested.connect(self.edit_transition)
        self.view.context_menu.connect(self._context_menu)

        self._build_actions()
        self.status_file = QtWidgets.QLabel()
        self.status_issues = QtWidgets.QLabel()
        self.statusBar().addWidget(self.status_file, 1)
        self.statusBar().addPermanentWidget(self.status_issues)
        self.resize(1600, 950)
        self.new_file(confirm=False)

    # actions ------------------------------------------------------------
    def _act(self, text, slot, shortcut=None, tip=None, view_only=False):
        a = QtGui.QAction(text, self)
        if slot is not None:
            a.triggered.connect(slot)
        if shortcut:
            a.setShortcut(QtGui.QKeySequence(shortcut))
            if view_only:
                a.setShortcutContext(Qt.ShortcutContext.WidgetShortcut)
                self.view.addAction(a)
        if tip:
            a.setToolTip(tip)
        return a

    def _build_actions(self):
        SK = QtGui.QKeySequence.StandardKey
        self.a_new = self._act("New", lambda: self.new_file(), SK.New)
        self.a_open = self._act("Open…", self.open_file, SK.Open)
        self.a_save = self._act("Save", self.save, SK.Save)
        self.a_save_as = self._act("Save As…", self.save_as, SK.SaveAs)
        self.a_quit = self._act("Quit", self.close, SK.Quit)
        self.a_add = self._act(
            "＋ State", self.add_state_center, "A", "Add a state (A)", view_only=True
        )
        self.a_del = self._act(
            "Delete",
            self.delete_selected,
            SK.Delete,
            "Delete selection (Del)",
            view_only=True,
        )
        self.a_rename = self._act(
            "Rename…",
            lambda: self._with_state(self.prompt_rename),
            "F2",
            view_only=True,
        )
        self.a_fit = self._act(
            "Fit view", self.view.fit_all, "F", "Fit view (F)", view_only=True
        )
        self.a_check = self._act(
            "Check machine", self.show_issues, "Ctrl+K", "Validate the state machine"
        )
        self.a_live = self._act(
            "● Live",
            None,
            "Ctrl+L",
            "Live view: follow a running simulation via drake_probe (Ctrl+L)",
        )
        self.a_live.setCheckable(True)
        self.a_live.toggled.connect(self.set_live)

        mb = self.menuBar()
        m = mb.addMenu("&File")
        for a in (
            self.a_new,
            self.a_open,
            None,
            self.a_save,
            self.a_save_as,
            None,
            self.a_quit,
        ):
            m.addSeparator() if a is None else m.addAction(a)
        m = mb.addMenu("&Edit")
        for a in (self.a_add, self.a_rename, self.a_del, None, self.a_check):
            m.addSeparator() if a is None else m.addAction(a)
        m = mb.addMenu("&View")
        m.addAction(self.a_fit)
        m.addSeparator()
        for i, (dock, label) in enumerate(
            (
                (self.dock_signals, "Signals panel"),
                (self.dock_inspector, "Inspector panel"),
                (self.dock_live, "Live panel"),
            ),
            start=1,
        ):
            a = dock.toggleViewAction()
            a.setText(label)
            a.setShortcut(QtGui.QKeySequence(f"Ctrl+{i}"))
            self.addAction(a)  # shortcut works even while the menu is closed
            m.addAction(a)
        self.a_panels = self._act(
            "Hide all panels", self.toggle_panels, "Ctrl+H", "Hide / restore all side panels"
        )
        self.addAction(self.a_panels)
        m.addAction(self.a_panels)
        m.addSeparator()
        m.addAction(self.a_live)

        tb = self.addToolBar("Main")
        tb.setMovable(False)
        for a in (
            self.a_new,
            self.a_open,
            self.a_save,
            None,
            self.a_add,
            self.a_del,
            None,
            self.a_fit,
            self.a_check,
            None,
            self.a_live,
        ):
            tb.addSeparator() if a is None else tb.addAction(a)

    # state helpers ------------------------------------------------------
    def set_dirty(self, *_):
        if self._loading:
            return
        if not self.dirty:
            self.dirty = True
            self._update_title()
        self._update_status()

    def _update_title(self):
        name = self.path.name if self.path else "untitled.scxml"
        self.setWindowTitle(
            f"{name}{' •' if self.dirty else ''} — SCXML State Machine Editor"
        )

    def _update_status(self):
        sc = self.scene
        self.status_file.setText(
            f"{self.path or 'unsaved'}   ·   {len(sc.states)} states   ·   "
            f"{len(sc.transitions)} transitions   ·   {len(self.doc.signals)} signals"
        )
        issues = validate_machine(self.export_machine())
        if issues:
            self.status_issues.setText(
                f'<span style="color:{C.ORANGE}">⚠ {len(issues)} issue(s)</span>'
            )
            self.status_issues.setToolTip("\n".join(issues))
        else:
            self.status_issues.setText(f'<span style="color:{C.GREEN}">✓ valid</span>')
            self.status_issues.setToolTip("")

    def _selection_changed(self):
        try:
            sel = self.scene.selectedItems()
        except RuntimeError:  # scene already destroyed (app shutting down)
            return
        self.inspector.show_item(sel[0] if len(sel) == 1 else None)

    def _rebind(self):
        self._selection_changed()
        self._update_status()

    def _with_state(self, fn):
        sel = [i for i in self.scene.selectedItems() if isinstance(i, StateItem)]
        if sel:
            fn(sel[0])

    # editing ------------------------------------------------------------
    def add_state(self, pos: QPointF | None = None) -> StateItem:
        if pos is None:
            pos = self.view.mapToScene(self.view.viewport().rect().center()) - QPointF(
                StateItem.W / 2, 40
            )
        while any((s.pos() - pos).manhattanLength() < 30 for s in self.scene.states):
            pos += QPointF(30, 30)
        item = self.scene.add_state(
            StateData(self.scene.unique_state_name(), pos.x(), pos.y())
        )
        self.scene.clearSelection()
        item.setSelected(True)
        self.set_dirty()
        return item

    def add_state_center(self):
        self.add_state()

    def delete_selected(self):
        sel = self.scene.selectedItems()
        if sel:
            self.scene.remove_items(sel)
            self.set_dirty()
            self._selection_changed()

    def rename_state(self, item: StateItem, new: str) -> bool:
        if new == item.data.name:
            return True
        if not IDENT_RE.match(new):
            self.statusBar().showMessage(
                "State name must be an identifier (letters, digits, _)", 4000
            )
            return False
        if any(s.data.name == new for s in self.scene.states if s is not item):
            self.statusBar().showMessage(f"A state named '{new}' already exists", 4000)
            return False
        item.data.name = new
        item.refresh()
        self.set_dirty()
        self._selection_changed()
        return True

    def prompt_rename(self, item: StateItem):
        new, ok = QtWidgets.QInputDialog.getText(
            self, "Rename state", "State name:", text=item.data.name
        )
        if ok:
            self.rename_state(item, new.strip())

    def set_initial(self, item):
        self.scene.set_initial(item)
        self.set_dirty()
        self._selection_changed()

    def add_transition(self, src, dst):
        t = self.scene.add_transition(src, dst)
        self.scene.clearSelection()
        t.setSelected(True)
        self.set_dirty()
        return t

    def edit_transition(self, item: TransitionItem):
        if TransitionDialog(self, item).exec():
            self.set_dirty()
            self._selection_changed()

    def _context_menu(self, item, scene_pos: QPointF, global_pos):
        m = QtWidgets.QMenu(self)
        if isinstance(item, StateItem):
            m.addAction("Rename…", lambda: self.prompt_rename(item))
            a = m.addAction("Set as initial state", lambda: self.set_initial(item))
            a.setEnabled(not item.is_initial)
            sub = m.addMenu("Add transition to")
            for s in self.scene.states:
                sub.addAction(
                    s.data.name + ("  (self-loop)" if s is item else ""),
                    lambda s=s: self.add_transition(item, s),
                )
            m.addSeparator()
            m.addAction("Delete state", self.delete_selected)
        elif isinstance(item, TransitionItem):
            m.addAction("Edit transition…", lambda: self.edit_transition(item))
            m.addAction(
                "Higher priority",
                lambda: (self.scene.move_priority(item, -1), self._selection_changed()),
            )
            m.addAction(
                "Lower priority",
                lambda: (self.scene.move_priority(item, 1), self._selection_changed()),
            )
            m.addSeparator()
            m.addAction("Delete transition", self.delete_selected)
        else:
            m.addAction(
                "Add state here",
                lambda: self.add_state(scene_pos - QPointF(StateItem.W / 2, 17)),
            )
            m.addAction(self.a_fit)
        m.exec(global_pos)

    def _docks(self):
        return [self.dock_signals, self.dock_inspector, self.dock_live]

    def toggle_panels(self):
        """Hide every visible side panel, or bring back the ones last hidden."""
        visible = [d for d in self._docks() if d.isVisible()]
        if visible:
            self._hidden_docks = visible
            for d in visible:
                d.hide()
        else:
            for d in getattr(self, "_hidden_docks", None) or [
                self.dock_signals,
                self.dock_inspector,
            ]:
                d.show()

    def set_live(self, on: bool):
        if self.a_live.isChecked() != on:
            self.a_live.setChecked(on)  # re-enters via toggled
            return
        self.dock_live.setVisible(on)
        if on:
            self.dock_live.raise_()
            self.live.start()
        else:
            self.live.stop()

    def set_active_state(self, name: str | None):
        """Hook for live monitoring: highlight the state the running system is in."""
        dim = any(s.data.name == name for s in self.scene.states)
        for s in self.scene.states:
            s.set_active(s.data.name == name, dim_others=dim)
        for t in self.scene.transitions:
            t.setOpacity(StateItem.DIM_OPACITY if (dim and not t.is_live) else 1.0)

    # files --------------------------------------------------------------
    def export_machine(self) -> Machine:
        sc = self.scene
        trans = []
        for t in sc.transitions:
            d = copy.copy(t.data)
            d.source, d.target = t.src.data.name, t.dst.data.name
            trans.append(d)
        name = self.path.stem if self.path else "StateMachine"
        return Machine(
            name,
            self.doc.signals,
            [s.data for s in sc.states],
            trans,
            sc.initial.data.name if sc.initial else None,
        )

    def load_machine(self, m: Machine):
        self._loading = True
        self.live.reset()
        self.scene.clear_all()
        self.doc.signals = m.signals
        by_name = {}
        for st in m.states:
            by_name[st.name] = self.scene.add_state(st)
        self.scene.set_initial(by_name.get(m.initial))
        for tr in m.transitions:
            self.scene.add_transition(by_name[tr.source], by_name[tr.target], tr)
        self.doc.signals_changed.emit()
        self._loading = False
        self.dirty = False
        self._update_title()
        self._update_status()
        self.inspector.show_item(None)
        QtCore.QTimer.singleShot(0, self.view.fit_all)

    def maybe_save(self) -> bool:
        if not self.dirty:
            return True
        r = QtWidgets.QMessageBox.question(
            self,
            "Unsaved changes",
            "Save changes to the current state machine?",
            QtWidgets.QMessageBox.StandardButton.Save
            | QtWidgets.QMessageBox.StandardButton.Discard
            | QtWidgets.QMessageBox.StandardButton.Cancel,
        )
        if r == QtWidgets.QMessageBox.StandardButton.Save:
            return self.save()
        return r == QtWidgets.QMessageBox.StandardButton.Discard

    def new_file(self, confirm=True):
        if confirm and not self.maybe_save():
            return
        self.path = None
        self.load_machine(Machine())

    def open_file(self, path=None):
        if not self.maybe_save():
            return
        if not path:
            path, _ = QtWidgets.QFileDialog.getOpenFileName(
                self, "Open state machine", "", "SCXML (*.scxml *.xml);;All files (*)"
            )
            if not path:
                return
        try:
            m, warnings = read_scxml(path)
        except Exception as e:
            QtWidgets.QMessageBox.critical(
                self, "Could not open file", f"{path}\n\n{e}"
            )
            return
        self.path = Path(path)
        self.load_machine(m)
        if warnings:
            QtWidgets.QMessageBox.warning(
                self, "Imported with warnings", "\n".join(warnings)
            )

    def save(self) -> bool:
        if self.path is None:
            return self.save_as()
        try:
            write_scxml(self.path, self.export_machine())
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "Could not save", str(e))
            return False
        self.dirty = False
        self._update_title()
        self._update_status()
        self.statusBar().showMessage(f"Saved {self.path}", 3000)
        return True

    def save_as(self) -> bool:
        start = str(self.path) if self.path else "state_machine.scxml"
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self, "Save state machine", start, "SCXML (*.scxml)"
        )
        if not path:
            return False
        if not path.endswith((".scxml", ".xml")):
            path += ".scxml"
        self.path = Path(path)
        return self.save()

    def show_issues(self):
        issues = validate_machine(self.export_machine())
        if issues:
            QtWidgets.QMessageBox.warning(
                self, "State machine issues", "\n".join(f"• {i}" for i in issues)
            )
        else:
            QtWidgets.QMessageBox.information(self, "State machine", "No issues found.")

    def closeEvent(self, e):
        e.accept() if self.maybe_save() else e.ignore()


def apply_theme(app: QtWidgets.QApplication):
    app.setStyle("Fusion")
    pal = QtGui.QPalette()
    roles = QtGui.QPalette.ColorRole
    for role, col in [
        (roles.Window, C.BG),
        (roles.WindowText, C.FG),
        (roles.Base, C.BG_DARK),
        (roles.AlternateBase, C.BG_LIGHT),
        (roles.Text, C.FG),
        (roles.Button, C.LINE),
        (roles.ButtonText, C.FG),
        (roles.Highlight, C.COMMENT),
        (roles.HighlightedText, C.FG),
        (roles.ToolTipBase, C.BG_DARK),
        (roles.ToolTipText, C.FG),
        (roles.PlaceholderText, C.COMMENT),
        (roles.Link, C.CYAN),
    ]:
        pal.setColor(role, QtGui.QColor(col))
    app.setPalette(pal)
    import tempfile

    d = Path(tempfile.mkdtemp(prefix="scxml_editor_"))
    (d / "arrow.svg").write_text(
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 10 10"><path d="M1 3 L5 7 L9 3" '
        f'fill="none" stroke="{C.PURPLE}" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round"/></svg>'
    )
    (d / "check.svg").write_text(
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 14 14"><path d="M3 7.5 L6 10.5 L11.5 4" '
        f'fill="none" stroke="{C.BG}" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round"/></svg>'
    )
    app.setStyleSheet(
        QSS.replace("@ARROW@", (d / "arrow.svg").as_posix()).replace(
            "@CHECK@", (d / "check.svg").as_posix()
        )
    )


def main():
    app = QtWidgets.QApplication(sys.argv)
    app.setApplicationName("SCXML State Machine Editor")
    apply_theme(app)
    ap = argparse.ArgumentParser(description="SCXML state machine editor")
    ap.add_argument("file", nargs="?", help="SCXML file to open")
    ap.add_argument(
        "--live",
        nargs="?",
        const="",
        metavar="VALUES_JSON",
        help="start in live view; optionally the drake_probe values file "
        "(default: newest in ~/.cache/drake_diagram_viewer)",
    )
    args = ap.parse_args(app.arguments()[1:])
    w = MainWindow()
    if args.file:
        w.open_file(args.file)
    if args.live is not None:
        if args.live:
            w.live.explicit_path = Path(args.live).expanduser()
        w.set_live(True)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
