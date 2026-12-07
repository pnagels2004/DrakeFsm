#!/usr/bin/env python3
"""
Orchestration Editor
====================

State machine & behaviour tree editor for Drake.

Graphical editor for SCXML state machines and BehaviorTree.CPP-style behaviour
trees meant to drive a Drake LeafSystem (drake_scxml.ScxmlStateMachine /
drake_bt.BehaviorTreeSystem).  The editor switches mode with the file type
(File > New state machine / New behaviour tree, or open a .scxml / .bt.xml).

    python orchestration_editor.py [machine.scxml | tree.bt.xml] [--bt]

The rest of this docstring describes state machine mode; see README.md and
drake_bt.py for behaviour trees.

Requires PySide6 (pip install PySide6).

Workflow
--------
* Left panel  - define Inputs, Outputs and Variables (name, type, size, default).
* Canvas      - right-click / "Add state" (shortcut A) to add a state.
                Double-click a state to rename it.
                Drag from the purple dot on a state's header (or Shift+drag the
                state) onto another state to create a transition.
                Double-click a transition to edit its condition.
                Mouse wheel or Ctrl+Up/Down = zoom, right-drag or arrows = pan,
                Delete = remove selection.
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
    "time_in_node": "time since the behaviour-tree action started [s]",
    "context_time": "Drake context time, context.get_time() [s]",
}
# built-ins available in each editor mode
FSM_BUILTINS = ("t", "time_in_state", "context_time")
BT_BUILTINS = ("t", "time_in_node", "context_time")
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


# --- behaviour trees ---------------------------------------------------------
BT_CONTROL = ["Sequence", "ReactiveSequence", "Fallback", "ReactiveFallback", "Parallel"]
BT_DECORATOR = [
    "Inverter",
    "ForceSuccess",
    "ForceFailure",
    "Repeat",
    "RetryUntilSuccessful",
    "Timeout",
]
BT_LEAF = ["Action", "Condition", "AlwaysSuccess", "AlwaysFailure"]
BT_NODE_W = 220  # width of a node box on the canvas
BT_TYPES = BT_CONTROL + BT_DECORATOR + BT_LEAF
# integer parameters: type -> [(name, default, minimum, tooltip)]
BT_PARAMS = {
    "Parallel": [
        ("success_count", -1, -1, "children that must succeed (-1 = all)"),
        ("failure_count", 1, -1, "children that may fail before failing (-1 = all)"),
    ],
    "Repeat": [("num_cycles", -1, -1, "successful runs before SUCCESS (-1 = forever)")],
    "RetryUntilSuccessful": [
        ("num_attempts", -1, -1, "attempts before FAILURE (-1 = forever)")
    ],
    "Timeout": [("msec", 1000, 1, "fail (and halt the child) after this many ms")],
}
BT_GLYPH = {
    "Sequence": "→",
    "ReactiveSequence": "⇢",
    "Fallback": "?",
    "ReactiveFallback": "⁇",
    "Parallel": "⇉",
    "Inverter": "¬",
    "ForceSuccess": "✓",
    "ForceFailure": "✗",
    "Repeat": "↻",
    "RetryUntilSuccessful": "⟲",
    "Timeout": "⏱",
    "Action": "▶",
    "Condition": "◆",
    "AlwaysSuccess": "✓",
    "AlwaysFailure": "✗",
}
BT_HELP = {
    "Sequence": "Ticks children left to right; fails on the first failure. "
    "Remembers a RUNNING child and resumes there.",
    "ReactiveSequence": "Like Sequence, but restarts from the first child every tick "
    "(conditions are re-checked) and halts a running child that is no longer reached.",
    "Fallback": "Ticks children left to right; succeeds on the first success. "
    "Remembers a RUNNING child and resumes there.",
    "ReactiveFallback": "Like Fallback, but restarts from the first child every tick, "
    "so a higher-priority child can pre-empt a running one.",
    "Parallel": "Ticks all children every tick; SUCCESS once success_count succeeded, "
    "FAILURE once failure_count failed.",
    "Inverter": "Swaps SUCCESS and FAILURE.",
    "ForceSuccess": "Turns FAILURE into SUCCESS.",
    "ForceFailure": "Turns SUCCESS into FAILURE.",
    "Repeat": "Re-runs its child until it has succeeded num_cycles times; "
    "fails if the child fails.",
    "RetryUntilSuccessful": "Re-runs its child after a failure, up to num_attempts times.",
    "Timeout": "Fails and halts its child if it is still running after msec.",
    "Action": "On start it sets the checked outputs / variables. Then FAILURE if the "
    "failure expression is true or the timeout passed, SUCCESS if the success "
    "expression is true (or empty), RUNNING otherwise.",
    "Condition": "SUCCESS if the expression is true (or empty), FAILURE otherwise.",
    "AlwaysSuccess": "Returns SUCCESS.",
    "AlwaysFailure": "Returns FAILURE.",
}


def bt_category(t: str) -> str:
    return (
        "control" if t in BT_CONTROL else "decorator" if t in BT_DECORATOR else "leaf"
    )


def bt_max_children(t: str) -> int:
    return {"control": 10**9, "decorator": 1, "leaf": 0}[bt_category(t)]


@dataclass
class BtNodeData:
    type: str
    name: str = ""
    x: float = 0.0
    y: float = 0.0
    description: str = ""
    params: dict = field(default_factory=dict)
    cond: str = ""  # Condition
    success: str = ""  # Action
    failure: str = ""  # Action
    timeout: float | None = None  # Action [s]
    assignments: dict = field(default_factory=dict)  # Action: signal -> Assignment
    children: list = field(default_factory=list)  # used for I/O only

    def __post_init__(self):
        for p, default, *_ in BT_PARAMS.get(self.type, []):
            self.params.setdefault(p, default)

    def walk(self):
        yield self
        for c in self.children:
            yield from c.walk()


@dataclass
class BehaviorTree:
    name: str = "BehaviorTree"
    signals: list = field(default_factory=list)
    root: BtNodeData | None = None
    detached: list = field(default_factory=list)  # subtrees not under the root
    on_finish: str = "restart"  # restart | hold

    def nodes(self):
        for r in ([self.root] if self.root else []) + self.detached:
            yield from r.walk()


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


def _write_assign(parent, name, a: Assignment, sig: SignalDef, tag=None):
    expr = a.expr if a.mode == "expr" else value_to_expr(sig.type, a.value)
    attrs = {"location": name, "expr": expr, _dk("mode"): a.mode}
    if a.value is not None:
        attrs[_dk("value")] = json.dumps(a.value)
    ET.SubElement(parent, tag or _q("assign"), attrs)


def _write_datamodel(parent, tag_dm, tag_data, signals):
    if not signals:
        return
    dm = ET.SubElement(parent, tag_dm)
    for s in signals:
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
        ET.SubElement(dm, tag_data, a)


def _read_signal(d, sigs: dict, warnings: list, builtins):
    """One <data> / <dk:data> element -> sigs[name]."""
    name = d.get("id")
    if not name:
        return
    if name in builtins:
        warnings.append(f"'{name}' is a built-in and was ignored")
        return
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


def _read_assign(el, sigs: dict, warnings: list, builtins) -> tuple[str, Assignment]:
    """One <assign> / <dk:assign> element -> (signal name, Assignment)."""
    name = el.get("location", "")
    if name in builtins:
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


def write_scxml(path, m: Machine):
    attrs = {"version": "1.0", "datamodel": "python", "name": m.name}
    if m.initial:
        attrs["initial"] = m.initial
    root = ET.Element(_q("scxml"), attrs)
    sigs = {s.name: s for s in m.signals}
    order = [s.name for s in m.signals]
    _write_datamodel(root, _q("datamodel"), _q("data"), m.signals)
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
            _read_signal(d, sigs, warnings, FSM_BUILTINS)

    def read_assign(el) -> tuple[str, Assignment]:
        return _read_assign(el, sigs, warnings, FSM_BUILTINS)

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
    known = {s.name for s in m.signals} | set(FSM_BUILTINS)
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


# --- behaviour tree I/O -------------------------------------------------------
BT_LEAF_IDS = {"Action": "Assign", "Condition": "Expr"}


def file_kind(path) -> str:
    """'fsm' for an SCXML file, 'bt' for a BehaviorTree.CPP-style <root> file."""
    tag = _local(ET.parse(path).getroot().tag)
    if tag == "scxml":
        return "fsm"
    if tag == "root":
        return "bt"
    raise ValueError(f"Unknown file type: root element <{tag}>")


def _write_bt_node(parent, n: BtNodeData, sigs: dict, order: list):
    a = {}
    if n.type in BT_LEAF_IDS:
        a["ID"] = BT_LEAF_IDS[n.type]
    a["name"] = n.name or n.type
    for p, *_ in BT_PARAMS.get(n.type, []):
        a[p] = str(int(n.params[p]))
    if n.type == "Condition" and n.cond.strip():
        a[_dk("cond")] = n.cond.strip()
    if n.type == "Action":
        if n.success.strip():
            a[_dk("success")] = n.success.strip()
        if n.failure.strip():
            a[_dk("failure")] = n.failure.strip()
        if n.timeout is not None:
            a[_dk("timeout")] = repr(float(n.timeout))
    a[_dk("x")], a[_dk("y")] = f"{n.x:.0f}", f"{n.y:.0f}"
    if n.description:
        a[_dk("description")] = n.description
    el = ET.SubElement(parent, n.type, a)
    if n.type == "Action":
        for name in (k for k in order if k in n.assignments):
            _write_assign(el, name, n.assignments[name], sigs[name], tag=_dk("assign"))
    for c in n.children:
        _write_bt_node(el, c, sigs, order)


def write_bt(path, tree: BehaviorTree):
    root = ET.Element(
        "root",
        {
            "BTCPP_format": "4",
            "main_tree_to_execute": tree.name,
            _dk("on_finish"): tree.on_finish,
        },
    )
    sigs = {s.name: s for s in tree.signals}
    order = [s.name for s in tree.signals]
    _write_datamodel(root, _dk("datamodel"), _dk("data"), tree.signals)
    bt = ET.SubElement(root, "BehaviorTree", {"ID": tree.name})
    if tree.root is not None:
        _write_bt_node(bt, tree.root, sigs, order)
    if tree.detached:
        # Nodes not connected to the root: kept for the editor, ignored by the runtime.
        scratch = ET.SubElement(root, _dk("detached"))
        for n in tree.detached:
            _write_bt_node(scratch, n, sigs, order)
    et = ET.ElementTree(root)
    ET.indent(et, "  ")
    et.write(path, encoding="utf-8", xml_declaration=True)


def read_bt(path) -> tuple[BehaviorTree, list[str]]:
    """Returns the tree and a list of warnings."""
    warnings = []
    root = ET.parse(path).getroot()
    if _local(root.tag) != "root":
        raise ValueError("Root element is not <root>")
    sigs: dict[str, SignalDef] = {}
    for dm in (c for c in root if _local(c.tag) == "datamodel"):
        for d in (c for c in dm if _local(c.tag) == "data"):
            _read_signal(d, sigs, warnings, BT_BUILTINS)

    placed = []

    def node(el) -> BtNodeData | None:
        t = _local(el.tag)
        if t not in BT_TYPES:
            warnings.append(f"Unsupported node <{t}> skipped (with its children)")
            return None
        x, y = el.get(_dk("x")), el.get(_dk("y"))
        n = BtNodeData(
            t,
            el.get("name") or el.get("ID") or t,
            float(x or 0),
            float(y or 0),
            el.get(_dk("description"), ""),
        )
        placed.append(x is not None and y is not None)
        for p, default, *_ in BT_PARAMS.get(t, []):
            try:
                n.params[p] = int(el.get(p, default))
            except ValueError:
                warnings.append(f"{t} '{n.name}': bad {p}={el.get(p)!r}, using {default}")
        n.cond = el.get(_dk("cond"), "")
        n.success = el.get(_dk("success"), "")
        n.failure = el.get(_dk("failure"), "")
        raw = (el.get(_dk("timeout")) or "").strip()
        n.timeout = float(raw) if raw else None
        for c in el:
            if _local(c.tag) == "assign":
                name, a = _read_assign(c, sigs, warnings, BT_BUILTINS)
                if name is not None:
                    n.assignments[name] = a
            else:
                child = node(c)
                if child is not None:
                    n.children.append(child)
        return n

    trees = [c for c in root if _local(c.tag) == "BehaviorTree"]
    main = root.get("main_tree_to_execute")
    tree_el = next((t for t in trees if t.get("ID") == main), trees[0] if trees else None)
    if len(trees) > 1:
        warnings.append(f"Only the main tree '{tree_el.get('ID')}' was loaded")
    bt = BehaviorTree(
        name=(tree_el.get("ID") if tree_el is not None else None) or Path(path).stem
    )
    bt.on_finish = root.get(_dk("on_finish"), "restart")
    tops = [n for n in (node(c) for c in (tree_el if tree_el is not None else [])) if n]
    if tops:
        bt.root = tops[0]
        bt.detached = tops[1:]
        if len(tops) > 1:
            warnings.append("The tree has more than one top node; extras are detached")
    for sc in (c for c in root if _local(c.tag) == "detached"):
        bt.detached += [n for n in (node(c) for c in sc) if n]
    bt.signals = list(sigs.values())
    if not all(placed):
        bt_auto_layout(bt)
    return bt, warnings


def bt_auto_layout(tree: BehaviorTree, heights: dict | None = None):
    """Tidy top-down layout: leaves side by side, parents centred above children.

    heights: optional {id(node): height} to space rows by the tallest node."""
    W, GAP_X, GAP_Y = BT_NODE_W, 40, 60
    depth_h: dict[int, float] = {}

    def measure(n, d):
        h = (heights or {}).get(id(n), 80)
        depth_h[d] = max(depth_h.get(d, 0), h)
        for c in n.children:
            measure(c, d + 1)

    tops = ([tree.root] if tree.root else []) + tree.detached
    for r in tops:
        measure(r, 0)
    ys, y = {}, 0.0
    for d in sorted(depth_h):
        ys[d] = y
        y += depth_h[d] + GAP_Y
    cursor = [0.0]

    def place(n, d):
        n.y = ys[d]
        if not n.children:
            n.x = cursor[0]
            cursor[0] += W + GAP_X
        else:
            for c in n.children:
                place(c, d + 1)
            n.x = (n.children[0].x + n.children[-1].x) / 2
        n.x, n.y = round(n.x / 10) * 10, round(n.y / 10) * 10

    for r in tops:
        place(r, 0)
        cursor[0] += GAP_X


def bt_node_order(path) -> list[str]:
    """Node names in document (pre-)order of the main tree = node_status index."""
    root = ET.parse(path).getroot()
    trees = [c for c in root if _local(c.tag) == "BehaviorTree"]
    main = root.get("main_tree_to_execute")
    tree_el = next((t for t in trees if t.get("ID") == main), trees[0] if trees else None)
    out = []

    def walk(el):
        t = _local(el.tag)
        if t in BT_TYPES:
            out.append(el.get("name") or el.get("ID") or t)
            for c in el:
                walk(c)

    for c in tree_el if tree_el is not None else []:
        walk(c)
    return out


def validate_tree(tree: BehaviorTree) -> list[str]:
    issues = []
    if tree.root is None:
        return ["Tree has no root node"]
    known = {s.name for s in tree.signals} | set(BT_BUILTINS)
    sigs = {s.name: s for s in tree.signals}
    names = {}
    for n in tree.root.walk():
        names[n.name] = names.get(n.name, 0) + 1
        label = f"{n.type} '{n.name}'"
        k, mx = len(n.children), bt_max_children(n.type)
        cat = bt_category(n.type)
        if cat == "control" and k == 0:
            issues.append(f"{label} has no children")
        elif cat == "decorator" and k != 1:
            issues.append(f"{label} needs exactly one child (has {k})")
        elif k > mx:
            issues.append(f"{label} cannot have children")
        if "," in n.name:
            issues.append(f"{label}: node names cannot contain ','")
        for attr in ("cond", "success", "failure"):
            ok, msg = check_expr(getattr(n, attr), known)
            if not ok:
                issues.append(f"{label} {attr}: {msg}")
        for name, a in n.assignments.items():
            if a.mode == "expr":
                if not a.expr.strip():
                    issues.append(f"{label}: empty expression for '{name}'")
                elif not check_expr(a.expr, known)[0]:
                    issues.append(f"{label}, '{name}': invalid expression")
            if name in sigs and sigs[name].kind == "input":
                issues.append(f"{label}: cannot assign input '{name}'")
        if n.type == "Parallel":
            sc = n.params["success_count"]
            if sc > k:
                issues.append(f"{label}: success_count {sc} > {k} children")
    for name, c in names.items():
        if c > 1:
            issues.append(f"Node name '{name}' is used {c}× (live view needs unique names)")
    for n in tree.detached:
        issues.append(f"{n.type} '{n.name}' is not connected to the root (ignored)")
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
class CanvasScene(QtWidgets.QGraphicsScene):
    """Dotted-grid scene shared by the state machine and behaviour tree canvases."""

    modified = QtCore.Signal()
    rename_requested = QtCore.Signal(object)

    def __init__(self, doc: "Document"):
        super().__init__()
        self.doc = doc
        # Large enough that even at minimum zoom (0.15) it is wider than any screen;
        # otherwise Qt centres the scene and the diagram jumps when panels toggle.
        self.setSceneRect(-25000, -25000, 50000, 50000)
        self._temp = None
        self._conn_src = None
        self._conn_start = QPointF()

    def content_items(self) -> list:
        """Items that make up the drawing (for fit-to-view)."""
        raise NotImplementedError

    def assignment_dicts(self):
        """Every {signal name: Assignment} dict in the document."""
        raise NotImplementedError

    def expr_holders(self):
        """(object, attribute) pairs of every free-standing expression string."""
        raise NotImplementedError

    plain_background = False  # True: no dot grid (web view export)

    def drawBackground(self, p: QtGui.QPainter, rect: QRectF):
        p.fillRect(rect, QtGui.QColor(C.BG))
        if self.plain_background:
            return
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


class StateScene(CanvasScene):
    edit_transition_requested = QtCore.Signal(object)

    def __init__(self, doc: "Document"):
        super().__init__(doc)
        self.states: list[StateItem] = []
        self.transitions: list[TransitionItem] = []
        self.initial: StateItem | None = None

    def content_items(self):
        return self.states + self.transitions

    def assignment_dicts(self):
        for s in self.states:
            yield s.data.assignments
        for t in self.transitions:
            yield t.data.actions

    def expr_holders(self):
        for t in self.transitions:
            yield t.data, "cond"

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
        self._origin = None

    def _window_origin(self):
        return self.viewport().mapTo(self.window(), QtCore.QPoint(0, 0))

    def showEvent(self, e):
        super().showEvent(e)
        self._origin = self._window_origin()

    def resizeEvent(self, e):
        # When side panels are shown / hidden the canvas grows or shrinks on that
        # side. Scroll by the same amount so the diagram stays put on screen
        # instead of jumping along with the viewport's top-left corner.
        super().resizeEvent(e)
        origin = self._window_origin()
        if self._origin is not None and origin != self._origin:
            d = origin - self._origin
            hs, vs = self.horizontalScrollBar(), self.verticalScrollBar()
            hs.setValue(hs.value() + d.x())
            vs.setValue(vs.value() + d.y())
        self._origin = origin

    def _zoom(self, f):
        z = self.transform().m11() * f
        if 0.15 < z < 4:
            self.scale(f, f)

    def wheelEvent(self, e):
        self._zoom(1.15 ** (e.angleDelta().y() / 120))

    def keyPressEvent(self, e):
        # Ctrl+Up / Ctrl+Down zoom around the view centre; plain arrows still pan.
        key = e.key()
        if e.modifiers() & Qt.KeyboardModifier.ControlModifier and key in (
            Qt.Key.Key_Up,
            Qt.Key.Key_Down,
        ):
            anchor = self.transformationAnchor()
            self.setTransformationAnchor(
                QtWidgets.QGraphicsView.ViewportAnchor.AnchorViewCenter
            )
            self._zoom(1.15 if key == Qt.Key.Key_Up else 1 / 1.15)
            self.setTransformationAnchor(anchor)
            e.accept()
            return
        super().keyPressEvent(e)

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
        items = sc.content_items()
        if not items:
            self.resetTransform()
            self.centerOn(0, 0)
            return
        r = QRectF()
        for it in items:
            r = r.united(it.sceneBoundingRect())
        self.fitInView(r.adjusted(-80, -80, 80, 80), Qt.AspectRatioMode.KeepAspectRatio)
        if self.transform().m11() > 1.2:
            self.resetTransform()
            self.scale(1.2, 1.2)
            self.centerOn(r.center())


# =============================================================================
# Behaviour tree canvas
# =============================================================================
BT_IDLE, BT_RUNNING, BT_SUCCESS, BT_FAILURE = 0, 1, 2, 3
BT_STATUS_NAMES = ("IDLE", "RUNNING", "SUCCESS", "FAILURE")
BT_STATUS_COLOR = {BT_RUNNING: C.YELLOW, BT_SUCCESS: C.GREEN, BT_FAILURE: C.RED}


def bt_accent(t: str) -> str:
    if t in BT_CONTROL:
        return C.PURPLE
    if t in BT_DECORATOR:
        return C.PINK
    if t == "Condition":
        return C.CYAN
    if t == "Action":
        return C.GREEN
    return C.COMMENT


class BtNodeItem(QtWidgets.QGraphicsObject):
    W, HEADER, ROW, PAD, MAX_ROWS, HANDLE_R = BT_NODE_W, 34, 18, 7, 7, 6
    DIM_OPACITY = 0.45

    def __init__(self, data: BtNodeData, doc: "Document"):
        super().__init__()
        self.data, self.doc = data, doc
        self.parent_edge: BtEdgeItem | None = None
        self.child_edges: list[BtEdgeItem] = []
        self.is_root = self._hover = self._drop = self._connecting = False
        self.status = BT_IDLE  # live view
        self._rows: list = []  # [(label, label colour, text, text colour)]
        self._h = self.HEADER
        self._title_font = QtGui.QFont()
        self._title_font.setPointSizeF(10.5)
        self._title_font.setBold(True)
        self._small = QtGui.QFont()
        self._small.setPointSizeF(8)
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

    # structure ----------------------------------------------------------
    @property
    def max_children(self):
        return bt_max_children(self.data.type)

    def children(self) -> list["BtNodeItem"]:
        return [e.dst for e in sorted(self.child_edges, key=lambda e: e.dst.x())]

    def ancestors(self):
        n = self.parent_edge.src if self.parent_edge else None
        while n is not None:
            yield n
            n = n.parent_edge.src if n.parent_edge else None

    # geometry -----------------------------------------------------------
    def rect(self):
        return QRectF(0, 0, self.W, self._h)

    def scene_rect(self):
        return QRectF(self.pos(), QtCore.QSizeF(self.W, self._h))

    def boundingRect(self):
        return self.rect().adjusted(-8, -24, 8, 8 + self.HANDLE_R)

    def handle_pos(self):
        return QPointF(self.W / 2, self._h)

    def top_pos(self):
        return QPointF(self.W / 2, 0)

    def _on_handle(self, pos):
        if self.max_children == 0:
            return False
        d = pos - self.handle_pos()
        return math.hypot(d.x(), d.y()) <= self.HANDLE_R + 4

    def refresh(self):
        self.prepareGeometryChange()
        d, rows = self.data, []
        for p, *_ in BT_PARAMS.get(d.type, []):
            rows.append((p, C.COMMENT, str(d.params[p]), C.PURPLE))
        if d.type == "Condition":
            rows.append(("if", C.PINK, d.cond.strip() or "always", C.FG))
        elif d.type == "Action":
            for s in self.doc.signals:
                a = d.assignments.get(s.name)
                if a is None or s.kind == "input":
                    continue
                if a.mode == "expr":
                    rows.append((s.name, KIND_COLOR[s.kind], "ƒ " + (a.expr or "?"), C.PINK))
                else:
                    rows.append(
                        (s.name, KIND_COLOR[s.kind], value_display(s.type, a.value), C.YELLOW)
                    )
            rows.append(("until", C.COMMENT, d.success.strip() or "instant", C.FG))
            if d.failure.strip():
                rows.append(("fail if", C.COMMENT, d.failure.strip(), C.RED))
            if d.timeout is not None:
                rows.append(("timeout", C.COMMENT, f"{d.timeout:g} s", C.RED))
        self._rows = rows
        self.setToolTip(f"{d.type}: {BT_HELP.get(d.type, '')}")
        n = min(len(rows), self.MAX_ROWS) + (1 if len(rows) > self.MAX_ROWS else 0)
        self._h = self.HEADER + (n * self.ROW + 2 * self.PAD if n else 0)
        self.update()
        self.update_edges()

    def update_edges(self):
        for e in self.child_edges:
            e.update_path()
        if self.parent_edge is not None:
            # moving a child can change the order of its siblings
            for e in self.parent_edge.src.child_edges:
                e.update_path()

    def set_status(self, st: int, dim_others: bool = False):
        self.status = st
        self.setOpacity(self.DIM_OPACITY if (dim_others and st == BT_IDLE) else 1.0)
        self.update()

    def set_drop_target(self, on: bool):
        if self._drop != on:
            self._drop = on
            self.update()

    # painting -----------------------------------------------------------
    def paint(self, p: QtGui.QPainter, opt, widget=None):
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        r, sel, d = self.rect(), self.isSelected(), self.data
        accent = QtGui.QColor(bt_accent(d.type))
        live = BT_STATUS_COLOR.get(self.status)
        if live:
            glow = QtGui.QColor(live)
            glow.setAlpha(70)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(glow)
            p.drawRoundedRect(r.adjusted(-6, -6, 6, 6), 12, 12)
        path = QtGui.QPainterPath()
        radius = 16 if d.type == "Condition" else 8
        path.addRoundedRect(r, radius, radius)
        p.fillPath(path, QtGui.QColor(C.BG_LIGHT))
        p.save()
        p.setClipPath(path)
        head = QtGui.QColor(accent)
        head.setAlpha(55)
        p.fillRect(QRectF(0, 0, self.W, self.HEADER), QtGui.QColor(C.LINE))
        p.fillRect(QRectF(0, 0, self.W, self.HEADER), head)
        p.fillRect(QRectF(0, 0, 4, self._h), accent)
        p.restore()
        border = (
            C.CYAN
            if self._drop
            else C.PINK
            if sel
            else live
            if live
            else C.GREEN
            if self.is_root
            else C.LINE
        )
        p.setPen(QtGui.QPen(QtGui.QColor(border), 2.2 if (sel or self._drop or live) else 1.3))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawPath(path)

        # header: glyph, name, type
        p.setFont(self._title_font)
        fm = QtGui.QFontMetrics(self._title_font)
        p.setPen(accent)
        glyph = BT_GLYPH.get(d.type, "•")
        p.drawText(
            QRectF(12, 0, 22, self.HEADER),
            Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft,
            glyph,
        )
        # the name has priority; the type label is shown only if it still fits
        avail = self.W - 40
        title = fm.elidedText(d.name, Qt.TextElideMode.ElideRight, int(avail))
        p.setPen(QtGui.QColor(C.FG))
        p.drawText(
            QRectF(34, 0, avail, self.HEADER),
            Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft,
            title,
        )
        fs = QtGui.QFontMetrics(self._small)
        tw = fs.horizontalAdvance(d.type) + 8
        if d.name != d.type and fm.horizontalAdvance(title) + tw <= avail:
            p.setFont(self._small)
            p.setPen(QtGui.QColor(C.COMMENT))
            p.drawText(
                QRectF(self.W - tw - 6, 0, tw, self.HEADER),
                Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignRight,
                d.type,
            )

        # rows
        p.setFont(self._mono)
        fm = QtGui.QFontMetrics(self._mono)
        y = self.HEADER + self.PAD
        for label, lcol, text, tcol in self._rows[: self.MAX_ROWS]:
            base = y + (self.ROW - fm.height()) / 2 + fm.ascent()
            x = 12.0
            p.setPen(QtGui.QColor(lcol))
            lab = fm.elidedText(label, Qt.TextElideMode.ElideRight, 90)
            p.drawText(QPointF(x, base), lab)
            x += fm.horizontalAdvance(lab + " ")
            p.setPen(QtGui.QColor(tcol))
            p.drawText(
                QPointF(x, base),
                fm.elidedText(text, Qt.TextElideMode.ElideRight, int(self.W - 10 - x)),
            )
            y += self.ROW
        if len(self._rows) > self.MAX_ROWS:
            p.setPen(QtGui.QColor(C.COMMENT))
            p.drawText(
                QPointF(12, y + fm.ascent()), f"+{len(self._rows) - self.MAX_ROWS} more"
            )

        # root marker
        if self.is_root:
            p.setFont(self._small)
            p.setPen(QtGui.QColor(C.GREEN))
            p.drawText(
                QRectF(0, -22, self.W, 20),
                Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignBottom,
                "▼ ROOT",
            )

        # child handle
        if self.max_children and (
            self._hover or sel or self._connecting or not self.child_edges
        ):
            full = len(self.child_edges) >= self.max_children
            p.setPen(QtGui.QPen(QtGui.QColor(C.BG_DARK), 2))
            p.setBrush(QtGui.QColor(C.COMMENT if full else C.PURPLE))
            p.drawEllipse(self.handle_pos(), self.HANDLE_R, self.HANDLE_R)

    # interaction --------------------------------------------------------
    def itemChange(self, change, value):
        GIC = QtWidgets.QGraphicsItem.GraphicsItemChange
        if change == GIC.ItemPositionChange:
            return QPointF(round(value.x() / 10) * 10, round(value.y() / 10) * 10)
        if change == GIC.ItemPositionHasChanged:
            self.data.x, self.data.y = self.pos().x(), self.pos().y()
            self.update_edges()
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
        if (
            e.button() == Qt.MouseButton.LeftButton
            and self.max_children
            and (
                self._on_handle(e.pos())
                or e.modifiers() & Qt.KeyboardModifier.ShiftModifier
            )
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


class BtEdgeItem(QtWidgets.QGraphicsObject):
    """Parent (bottom) -> child (top) link; the badge shows the child's order."""

    def __init__(self, src: BtNodeItem, dst: BtNodeItem):
        super().__init__()
        self.src, self.dst = src, dst
        self._path = QtGui.QPainterPath()
        self._arrow = QtGui.QPolygonF()
        self._shape = QtGui.QPainterPath()
        self._badge = QRectF()
        self._order = ""
        self._hover = False
        self._font = mono_font(8)
        self.setFlag(QtWidgets.QGraphicsItem.GraphicsItemFlag.ItemIsSelectable)
        self.setAcceptHoverEvents(True)
        self.setZValue(0)
        src.child_edges.append(self)
        dst.parent_edge = self

    def detach(self):
        if self in self.src.child_edges:
            self.src.child_edges.remove(self)
        if self.dst.parent_edge is self:
            self.dst.parent_edge = None

    def update_path(self):
        if self.scene() is None:
            return
        self.prepareGeometryChange()
        s = self.src.mapToScene(self.src.handle_pos()) + QPointF(0, 2)
        e = self.dst.mapToScene(self.dst.top_pos()) - QPointF(0, 3)
        dy = max(40.0, abs(e.y() - s.y()) * 0.5)
        path = QtGui.QPainterPath(s)
        path.cubicTo(s + QPointF(0, dy), e - QPointF(0, dy), e)
        self._path = path
        size = 9
        self._arrow = QtGui.QPolygonF(
            [e, e + QPointF(-size * 0.45, -size), e + QPointF(size * 0.45, -size)]
        )
        sibs = self.src.children()
        self._order = str(sibs.index(self.dst) + 1) if len(sibs) > 1 else ""
        fm = QtGui.QFontMetrics(self._font)
        w = fm.horizontalAdvance(self._order) + 10
        c = path.pointAtPercent(0.5)
        self._badge = (
            QRectF(c.x() - w / 2, c.y() - 8, w, 16) if self._order else QRectF()
        )
        stroker = QtGui.QPainterPathStroker()
        stroker.setWidth(12)
        shape = stroker.createStroke(path)
        shape.addPolygon(self._arrow)
        if self._order:
            shape.addRoundedRect(self._badge, 6, 6)
        self._shape = shape
        self.update()

    def boundingRect(self):
        return self._shape.boundingRect().adjusted(-4, -4, 4, 4)

    def shape(self):
        return self._shape

    def paint(self, p: QtGui.QPainter, opt, widget=None):
        p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
        sel = self.isSelected()
        live = BT_STATUS_COLOR.get(self.dst.status)
        col = QtGui.QColor(
            C.PINK if sel else C.CYAN if self._hover else live if live else C.COMMENT
        )
        pen = QtGui.QPen(col, 2.4 if (sel or live) else 1.6)
        pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        p.setPen(pen)
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawPath(self._path)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(col)
        p.drawPolygon(self._arrow)
        if self._order:
            p.setBrush(QtGui.QColor(C.BG_DARK))
            p.setPen(QtGui.QPen(col, 1.2))
            p.drawRoundedRect(self._badge, 6, 6)
            p.setFont(self._font)
            p.setPen(QtGui.QColor(C.ORANGE))
            p.drawText(self._badge, Qt.AlignmentFlag.AlignCenter, self._order)

    def hoverEnterEvent(self, e):
        self._hover = True
        self.update()

    def hoverLeaveEvent(self, e):
        self._hover = False
        self.update()


class TreeScene(CanvasScene):
    message = QtCore.Signal(str)

    def __init__(self, doc: "Document"):
        super().__init__(doc)
        self.nodes: list[BtNodeItem] = []
        self.edges: list[BtEdgeItem] = []
        self.root: BtNodeItem | None = None

    def content_items(self):
        return self.nodes + self.edges

    def assignment_dicts(self):
        for n in self.nodes:
            yield n.data.assignments

    def expr_holders(self):
        for n in self.nodes:
            for attr in ("cond", "success", "failure"):
                yield n.data, attr

    # model ops ----------------------------------------------------------
    def add_node(self, data: BtNodeData) -> BtNodeItem:
        item = BtNodeItem(data, self.doc)
        self.addItem(item)
        self.nodes.append(item)
        if self.root is None:
            self.set_root(item)
        return item

    def connect_error(self, parent: BtNodeItem, child: BtNodeItem) -> str | None:
        if child is parent:
            return "A node cannot be its own child"
        if parent.max_children == 0:
            return f"{parent.data.type} nodes cannot have children"
        if len(parent.child_edges) >= parent.max_children:
            return f"{parent.data.type} '{parent.data.name}' already has its child"
        if child is self.root:
            return "The root cannot be a child (set another root first)"
        if child.parent_edge is not None and child.parent_edge.src is parent:
            return "Already connected"
        if child in parent.ancestors():
            return "That would create a loop"
        return None

    def add_edge(self, parent: BtNodeItem, child: BtNodeItem) -> BtEdgeItem:
        if child.parent_edge is not None:  # re-parent
            self.remove_items([child.parent_edge])
        e = BtEdgeItem(parent, child)
        self.addItem(e)
        self.edges.append(e)
        parent.update_edges()
        parent.update()
        return e

    def remove_items(self, items):
        edges = {e for e in items if isinstance(e, BtEdgeItem)}
        nodes = [n for n in items if isinstance(n, BtNodeItem)]
        for n in nodes:
            edges.update(n.child_edges)
            if n.parent_edge is not None:
                edges.add(n.parent_edge)
        for e in edges:
            parent = e.src
            e.detach()
            if e in self.edges:
                self.edges.remove(e)
            self.removeItem(e)
            parent.update_edges()
            parent.update()
        for n in nodes:
            self.nodes.remove(n)
            self.removeItem(n)
            if n is self.root:
                self.root = None
        if self.root is None:
            tops = [n for n in self.nodes if n.parent_edge is None]
            if tops:
                self.set_root(max(tops, key=lambda n: sum(1 for _ in self.subtree(n))))

    def subtree(self, item: BtNodeItem):
        yield item
        for c in item.children():
            yield from self.subtree(c)

    def set_root(self, item: BtNodeItem | None):
        if item is not None and item.parent_edge is not None:
            self.remove_items([item.parent_edge])
        if self.root is not None:
            self.root.is_root = False
            self.root.update()
        self.root = item
        if item is not None:
            item.is_root = True
            item.update()

    def refresh_all(self):
        for n in self.nodes:
            n.refresh()

    def node_at(self, pos):
        return next((i for i in self.items(pos) if isinstance(i, BtNodeItem)), None)

    def unique_name(self, base):
        names = {n.data.name for n in self.nodes}
        i = 1
        while f"{base}{i}" in names:
            i += 1
        return f"{base}{i}"

    def clear_all(self):
        self.clear()
        self.nodes.clear()
        self.edges.clear()
        self.root = None

    # tree <-> scene ------------------------------------------------------
    def export_tree(self, name, signals, on_finish) -> BehaviorTree:
        for n in self.nodes:
            n.data.children = [c.data for c in n.children()]
        tops = [n for n in self.nodes if n.parent_edge is None and n is not self.root]
        return BehaviorTree(
            name,
            signals,
            self.root.data if self.root else None,
            [n.data for n in tops],
            on_finish,
        )

    def load_tree(self, tree: BehaviorTree):
        by_id = {}
        for d in tree.nodes():
            by_id[id(d)] = self.add_node(d)
        for d in tree.nodes():
            for c in d.children:
                self.add_edge(by_id[id(d)], by_id[id(c)])
        self.set_root(by_id[id(tree.root)] if tree.root else None)

    def auto_layout(self):
        tree = self.export_tree("", [], "restart")
        bt_auto_layout(tree, {id(n.data): n._h for n in self.nodes})
        for n in self.nodes:
            n.setPos(n.data.x, n.data.y)

    # interactive connection --------------------------------------------
    def begin_connection(self, src: BtNodeItem, pos):
        self._conn_src, self._conn_start = src, pos
        self._temp = QtWidgets.QGraphicsPathItem()
        self._temp.setPen(QtGui.QPen(QtGui.QColor(C.PINK), 2, Qt.PenStyle.DashLine))
        self._temp.setZValue(10)
        self.addItem(self._temp)
        self.update_connection(pos)

    def update_connection(self, pos):
        start = self._conn_src.mapToScene(self._conn_src.handle_pos())
        dy = max(30.0, abs(pos.y() - start.y()) / 2)
        path = QtGui.QPainterPath(start)
        path.cubicTo(start + QPointF(0, dy), pos - QPointF(0, dy * 0.3), pos)
        self._temp.setPath(path)
        target = self.node_at(pos)
        ok = target is not None and not self.connect_error(self._conn_src, target)
        for n in self.nodes:
            n.set_drop_target(ok and n is target)

    def end_connection(self, pos):
        src, target = self._conn_src, self.node_at(pos)
        self.removeItem(self._temp)
        self._temp, self._conn_src = None, None
        for n in self.nodes:
            n.set_drop_target(False)
        if target is None or target is src:
            return
        err = self.connect_error(src, target)
        if err:
            self.message.emit(err)
            return
        e = self.add_edge(src, target)
        self.clearSelection()
        e.setSelected(True)
        self.modified.emit()

    # live view ----------------------------------------------------------
    def set_status(self, statuses: dict | None):
        """statuses: {node name: status} or None to clear."""
        dim = bool(statuses) and any(v for v in statuses.values())
        for n in self.nodes:
            n.set_status((statuses or {}).get(n.data.name, BT_IDLE), dim_others=dim)
        for e in self.edges:
            e.setOpacity(e.dst.opacity())
            e.update()


# =============================================================================
# Document (signals + coordination)
# =============================================================================
class Document(QtCore.QObject):
    signals_changed = QtCore.Signal()
    modified = QtCore.Signal()

    def __init__(self):
        super().__init__()
        self.signals: list[SignalDef] = []
        # current canvas: StateScene or TreeScene; both provide
        # assignment_dicts() and expr_holders() for signal rename / retype / removal
        self.scene = None
        self.builtins = FSM_BUILTINS

    def of_kind(self, kind):
        return [s for s in self.signals if s.kind == kind]

    def known_names(self):
        return {s.name for s in self.signals} | set(self.builtins)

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
        for assigns in self.scene.assignment_dicts():
            assigns.pop(sig.name, None)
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

        for assigns in self.scene.assignment_dicts():
            fix(assigns)
        for obj, attr in self.scene.expr_holders():
            setattr(obj, attr, rx.sub(new, getattr(obj, attr)))
        self._changed()

    def retype_signal(self, sig: SignalDef, t: str, size: int):
        sig.type, sig.size = t, max(1, size)
        sig.default = coerce_value(sig.default, t, sig.size)
        for assigns in self.scene.assignment_dicts():
            a = assigns.get(sig.name)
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


class ExprEdit(QtWidgets.QPlainTextEdit):
    """Small highlighted, validated editor for one Python expression."""

    changed = QtCore.Signal(str)

    def __init__(self, placeholder="", lines=2):
        super().__init__()
        self.setFont(mono_font(10))
        self.setPlaceholderText(placeholder)
        self.setTabChangesFocus(True)
        fm = QtGui.QFontMetrics(self.font())
        self.setFixedHeight(int(fm.lineSpacing() * lines + 14))
        self.hl = ExprHighlighter(self.document(), {})
        self._known: set = set()
        self.textChanged.connect(self._changed)

    def load(self, text, known, names_by_kind):
        self._known = known
        self.blockSignals(True)  # re-highlighting also emits textChanged
        self.hl.set_names(names_by_kind)
        self.setPlainText(text)
        self.blockSignals(False)
        self.validate()

    def text(self):
        return normalize_expr(self.toPlainText())

    def validate(self):
        ok, msg = check_expr(self.text(), self._known)
        set_invalid(self, not ok)
        self.setToolTip(msg)
        return ok

    def _changed(self):
        self.validate()
        self.changed.emit(self.text())


class BtNodePanel(QtWidgets.QWidget):
    def __init__(self, main: "MainWindow"):
        super().__init__()
        self.main, self.item = main, None
        v = QtWidgets.QVBoxLayout(self)
        v.setContentsMargins(10, 10, 10, 10)
        v.setSpacing(8)
        self.kind = heading("Node")
        v.addWidget(self.kind)
        self.name = QtWidgets.QLineEdit()
        f = self.name.font()
        f.setPointSizeF(12)
        f.setBold(True)
        self.name.setFont(f)
        self.name.editingFinished.connect(self._rename)
        v.addWidget(self.name)
        self.help = muted("")
        v.addWidget(self.help)
        self.root = QtWidgets.QCheckBox("Root of the tree")
        self.root.toggled.connect(self._root)
        v.addWidget(self.root)
        self.desc = QtWidgets.QLineEdit()
        self.desc.setPlaceholderText("Description (optional)")
        self.desc.textChanged.connect(lambda s: self._set("description", s))
        v.addWidget(self.desc)

        # integer parameters (rebuilt per node type)
        self.params_box = QtWidgets.QGroupBox("Parameters")
        self.params_form = QtWidgets.QFormLayout(self.params_box)
        v.addWidget(self.params_box)

        # condition
        self.cond_box = QtWidgets.QGroupBox("Condition")
        cl = QtWidgets.QVBoxLayout(self.cond_box)
        self.cond = ExprEdit("e.g.  start and not fault   (empty = always SUCCESS)")
        self.cond.changed.connect(lambda s: self._set("cond", s))
        cl.addWidget(self.cond)
        v.addWidget(self.cond_box)

        # action: completion
        self.done_box = QtWidgets.QGroupBox("Completion")
        form = QtWidgets.QFormLayout(self.done_box)
        self.success = ExprEdit("SUCCESS when true, e.g. time_in_node > 2.0\n(empty = immediately)")
        self.success.changed.connect(lambda s: self._set("success", s))
        self.failure = ExprEdit("FAILURE when true (optional)")
        self.failure.changed.connect(lambda s: self._set("failure", s))
        self.timeout = DoubleSpinBox()
        self.timeout.setRange(0.0, 1e6)
        self.timeout.setDecimals(3)
        self.timeout.setSuffix(" s")
        self.timeout.setSpecialValueText("none")
        self.timeout.setToolTip("FAILURE if still running after this time (0 = none)")
        self.timeout.valueChanged.connect(
            lambda x: self._set("timeout", x if x > 0 else None)
        )
        form.addRow("Success", self.success)
        form.addRow("Failure", self.failure)
        form.addRow("Timeout", self.timeout)
        v.addWidget(self.done_box)

        # action: assignments
        self.groups = {}
        for kind, title in (
            ("output", "Outputs set on start"),
            ("variable", "Variables set on start"),
        ):
            g = QtWidgets.QGroupBox(title)
            g.setSizePolicy(
                QtWidgets.QSizePolicy.Policy.Preferred,
                QtWidgets.QSizePolicy.Policy.Maximum,
            )
            gl = QtWidgets.QVBoxLayout(g)
            gl.setAlignment(Qt.AlignmentFlag.AlignTop)
            tbl = AssignmentTable()
            tbl.changed.connect(self._refresh_item)
            empty = muted(f"No {kind}s defined yet — add them in the Signals panel.")
            gl.addWidget(tbl)
            gl.addWidget(empty)
            self.groups[kind] = (g, tbl, empty)
            v.addWidget(g)
        self.note = muted(
            "Expressions may use inputs, outputs, variables, t, context_time and "
            "time_in_node (time since this action started)."
        )
        v.addWidget(self.note)
        v.addStretch()

    def bind(self, item: BtNodeItem):
        self.item = item
        d, doc = item.data, self.main.doc
        t = d.type
        self.kind.setText(f"{bt_category(t).upper()} NODE · {t.upper()}")
        self.kind.setStyleSheet(f"color: {bt_accent(t)};")
        for w in (self.name, self.root, self.desc, self.timeout):
            w.blockSignals(True)
        self.name.setText(d.name)
        set_invalid(self.name, False)
        self.help.setText(BT_HELP.get(t, ""))
        self.root.setChecked(item.is_root)
        self.desc.setText(d.description)
        self.timeout.setValue(d.timeout or 0.0)
        for w in (self.name, self.root, self.desc, self.timeout):
            w.blockSignals(False)

        while self.params_form.rowCount():
            self.params_form.removeRow(0)
        for p, default, lo, tip in BT_PARAMS.get(t, []):
            sb = SpinBox()
            sb.setRange(lo, 1_000_000)
            if lo < 0:
                sb.setSpecialValueText("-1  (all / forever)")
            sb.setValue(int(d.params.get(p, default)))
            sb.setToolTip(tip)
            sb.valueChanged.connect(lambda x, p=p: self._set_param(p, x))
            self.params_form.addRow(p, sb)
        self.params_box.setVisible(t in BT_PARAMS)

        known, names = doc.known_names(), doc.names_by_kind()
        self.cond_box.setVisible(t == "Condition")
        self.cond.load(d.cond, known, names)
        is_action = t == "Action"
        self.done_box.setVisible(is_action)
        self.success.load(d.success, known, names)
        self.failure.load(d.failure, known, names)
        for kind, (g, tbl, empty) in self.groups.items():
            g.setVisible(is_action)
            sigs = doc.of_kind(kind)
            tbl.setVisible(bool(sigs))
            empty.setVisible(not sigs)
            tbl.load(sigs, d.assignments, known)
        self.note.setVisible(t in ("Action", "Condition"))

    def _set(self, attr, value):
        if self.item and getattr(self.item.data, attr) != value:
            setattr(self.item.data, attr, value)
            self._refresh_item()

    def _set_param(self, p, value):
        if self.item:
            self.item.data.params[p] = value
            self._refresh_item()

    def _refresh_item(self):
        if self.item:
            self.item.refresh()
            self.main.set_dirty()

    def _rename(self):
        if self.item and self.name.text().strip() != self.item.data.name:
            if not self.main.rename_node(self.item, self.name.text().strip()):
                set_invalid(self.name, True)
                self.name.setText(self.item.data.name)
            else:
                set_invalid(self.name, False)

    def _root(self, on):
        if self.item:
            self.main.set_root(self.item if on else None)


class Inspector(QtWidgets.QScrollArea):
    def __init__(self, main):
        super().__init__()
        self.setWidgetResizable(True)
        self.stack = QtWidgets.QStackedWidget()
        empty = QtWidgets.QWidget()
        el = QtWidgets.QVBoxLayout(empty)
        el.setContentsMargins(16, 20, 16, 16)
        el.addWidget(heading("Inspector"))
        self.hint = muted("")
        el.addWidget(self.hint)
        el.addStretch()
        self.state = StatePanel(main)
        self.trans = TransitionPanel(main)
        self.node = BtNodePanel(main)
        for w in (empty, self.state, self.trans, self.node):
            self.stack.addWidget(w)
        self.setWidget(self.stack)
        self.set_mode("fsm")

    HINTS = {
        "fsm": "Select a state or transition on the canvas.\n\n"
        "•  A / right-click — add state\n"
        "•  drag the purple dot — connect states\n"
        "•  double-click state — rename\n"
        "•  double-click arrow — edit condition\n"
        "•  wheel / Ctrl+↑↓ — zoom,  right-drag / arrows — pan\n"
        "•  F — fit view,  Del — delete",
        "bt": "Select a node on the canvas.\n\n"
        "•  A / right-click — add a node\n"
        "•  right-click a node — add a child\n"
        "•  drag the purple dot at the bottom of a node onto another node "
        "to make it a child\n"
        "•  children run left to right (the numbers on the links)\n"
        "•  L — auto-layout,  F — fit view\n"
        "•  double-click — rename,  Del — delete\n"
        "•  wheel / Ctrl+↑↓ — zoom,  right-drag / arrows — pan",
    }

    def set_mode(self, mode):
        self.hint.setText(self.HINTS[mode])

    def show_item(self, item):
        if isinstance(item, BtNodeItem):
            self.node.bind(item)
            self.stack.setCurrentWidget(self.node)
        elif isinstance(item, StateItem):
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
BT_SYSTEM_TYPE = "BehaviorTreeSystem"
FSM_EXTRA_PORTS = ("active_state", "active_state_index", "events")
BT_EXTRA_PORTS = ("tree_status", "node_status", "running_leaves", "node_status_packed")
BT_PACK = 24  # must match drake_bt.PACK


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


def apply_live_visual(main: "MainWindow", visual: dict | None):
    """Show a live result on the canvas (None = no live highlighting).

    visual: {"mode": "fsm", "active": state, "edge": (from, to)} or
            {"mode": "bt", "statuses": {node name: status}}"""
    fsm = visual if visual and visual["mode"] == "fsm" else None
    edge = fsm["edge"] if fsm else None
    for tr in main.fsm_scene.transitions:
        tr.set_live(edge is not None and (tr.src.data.name, tr.dst.data.name) == edge)
    main.set_active_state(fsm["active"] if fsm else None)
    main.bt_scene.set_status(visual["statuses"] if visual and visual["mode"] == "bt" else None)


class LivePanel(QtWidgets.QWidget):
    POLL_MS = 200
    HISTORY = 200

    def __init__(self, main: "MainWindow", drives_canvas: bool = True):
        """drives_canvas=False: only compute (``self.visual``), never touch the
        editor's canvas (used by the web view's own live view)."""
        super().__init__()
        self.main = main
        self.drives_canvas = drives_canvas
        self.visual: dict | None = None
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
        self.l_state.setWordWrap(True)
        self.l_in_state = QtWidgets.QLabel("—")
        form.addRow("Sim time", self.l_time)
        form.addRow("Updated", self.l_age)
        form.addRow("Active state", self.l_state)
        form.addRow("In state for", self.l_in_state)
        self.form = form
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
    @property
    def system_type(self):
        return FSM_SYSTEM_TYPE if self.main.mode == "fsm" else BT_SYSTEM_TYPE

    def set_mode(self, mode):
        fsm = mode == "fsm"
        self.form.labelForField(self.l_state).setText(
            "Active state" if fsm else "Running"
        )
        self.form.labelForField(self.l_in_state).setText(
            "In state for" if fsm else "Tree status"
        )
        self.follow.setText(
            "Follow the active state on the canvas"
            if fsm
            else "Follow the running node on the canvas"
        )
        self.system.setToolTip(f"{self.system_type} systems found in the snapshot")
        self.system.clear()
        self.reset()
        self._mtime = None  # re-read the current snapshot for the new file / mode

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
        self._edge = None
        self.visual = None
        if hasattr(self, "history"):
            self.history.clear()
        if self.drives_canvas and hasattr(self.main, "fsm_scene"):
            apply_live_visual(self.main, None)

    def _show(self, visual):
        self.visual = visual
        if self.drives_canvas:
            apply_live_visual(self.main, visual)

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
        """Names indexed by active_state_index (state machine) or node_status
        (behaviour tree), plus a warning (or '')."""
        main = self.main
        if main.mode == "fsm":
            scene_names = [s.data.name for s in main.fsm_scene.states]
            order_fn = scxml_state_order
        else:
            root = main.export_tree().root
            scene_names = [n.name for n in root.walk()] if root else []
            order_fn = bt_node_order
        if main.path is None:
            return scene_names, "Unsaved file: the order may not match the simulation."
        try:
            mt = main.path.stat().st_mtime_ns
            if self._order_cache[:2] != (main.path, mt):
                self._order_cache = (main.path, mt, order_fn(main.path))
            names = self._order_cache[2]
        except (OSError, ET.ParseError):
            return scene_names, "Could not read the saved file; using canvas order."
        warn = "Unsaved changes: the simulation runs the saved file." if main.dirty else ""
        return names, warn

    def _update_systems(self, systems: dict):
        keys = [k for k, v in systems.items() if v.get("type") == self.system_type]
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
            self.warn.setText(f"No {self.system_type} system in this snapshot.")
            self.warn.show()
            return

        if self.main.mode == "fsm":
            self._process_fsm(sysd, t, warnings)
        else:
            self._process_bt(sysd, t, warnings)

        sigs = {s.name: s for s in self.main.doc.signals}
        extra = FSM_EXTRA_PORTS + BT_EXTRA_PORTS
        for kind, which in (("in", "inputs"), ("out", "outputs")):
            ports = [(n, d) for n, d in sysd.get(which, {}).items() if n not in extra]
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

    @staticmethod
    def _vector(sysd, port) -> tuple[list, bool]:
        d = sysd.get("outputs", {}).get(port, {})
        vals = d.get("values") or ([d["value"]] if "value" in d else [])
        return vals, bool(d.get("truncated"))

    def _process_bt(self, sysd, t, warnings):
        names, w = self._state_order()
        if w:
            warnings.append(w)
        vals, truncated = self._vector(sysd, "node_status")
        packed, ptrunc = self._vector(sysd, "node_status_packed")
        if packed and not ptrunc:  # exact, and never truncated by drake_probe
            n = len(names)
            vals = [(int(packed[i // BT_PACK]) >> (2 * (i % BT_PACK))) & 3 for i in range(n)
                    if i // BT_PACK < len(packed)]
            truncated = False
        statuses = None
        if not vals:
            warnings.append("node_status is missing from the snapshot.")
        else:
            if truncated:
                warnings.append(
                    "node_status was truncated by the probe; only the first "
                    f"{len(vals)} nodes are shown."
                )
            elif len(vals) != len(names):
                warnings.append(
                    f"The simulation has {len(vals)} nodes, the saved file {len(names)}."
                )
            statuses = {n: int(round(v)) for n, v in zip(names, vals)}
        by_name = {n.data.name: n for n in self.main.bt_scene.nodes}
        missing = [n for n in (statuses or {}) if n not in by_name]
        if missing:
            warnings.append(f"Not on the canvas (renamed?): {', '.join(missing[:5])}")
        self._show({"mode": "bt", "statuses": statuses})

        running = [
            n
            for n, st in (statuses or {}).items()
            if st == BT_RUNNING and (n not in by_name or by_name[n].max_children == 0)
        ]
        if running != self._last_state:
            self.history.insertItem(
                0, f"{t:10.3f} s  →  {', '.join(running) or '(nothing running)'}"
            )
            while self.history.count() > self.HISTORY:
                self.history.takeItem(self.history.count() - 1)
            self._last_state = running
        self.l_state.setText(", ".join(running) or "—")
        tv, _ = self._vector(sysd, "tree_status")
        st = int(round(tv[0])) if tv else None
        self.l_in_state.setText(BT_STATUS_NAMES[st] if st in range(4) else "—")
        self.l_in_state.setStyleSheet(
            f"color: {BT_STATUS_COLOR.get(st, C.FG)}; font-weight: bold;"
        )
        if running and running[0] in by_name and self.follow.isChecked() and self.drives_canvas:
            self.main.view.ensureVisible(by_name[running[0]], 60, 60)

    def _process_fsm(self, sysd, t, warnings):
        self.l_in_state.setStyleSheet("")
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
        by_name = {s.data.name: s for s in self.main.fsm_scene.states}
        if name is not None and name not in by_name:
            warnings.append(f"State '{name}' is not on the canvas (renamed?).")

        if name != self._last_state:
            self._edge = (self._last_state, name)  # the transition just taken
            self._state_since = t
            if name is not None:
                self.history.insertItem(0, f"{t:10.3f} s  →  {name}")
                while self.history.count() > self.HISTORY:
                    self.history.takeItem(self.history.count() - 1)
            self._last_state = name
        self._show({"mode": "fsm", "active": name, "edge": self._edge})
        self.l_state.setText(name or "—")
        self.l_in_state.setText(
            f"≥ {t - self._state_since:.3f} s" if self._state_since is not None else "—"
        )
        if name in by_name and self.follow.isChecked() and self.drives_canvas:
            self.main.view.ensureVisible(by_name[name], 60, 60)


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
        for n in FSM_BUILTINS:
            d = BUILTIN_NAMES[n]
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
        self.mode = "fsm"  # "fsm" (state machine) | "bt" (behaviour tree)
        self.bt_on_finish = "restart"
        self.doc = Document()
        self.fsm_scene = StateScene(self.doc)
        self.bt_scene = TreeScene(self.doc)
        self.scene = self.fsm_scene  # the scene of the current mode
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

        for sc in (self.fsm_scene, self.bt_scene):
            sc.modified.connect(self.set_dirty)
            sc.selectionChanged.connect(self._selection_changed)
            sc.rename_requested.connect(self.prompt_rename)
        self.doc.modified.connect(self.set_dirty)
        self.doc.signals_changed.connect(
            lambda: QtCore.QTimer.singleShot(0, self._rebind)
        )
        self.fsm_scene.edit_transition_requested.connect(self.edit_transition)
        self.bt_scene.message.connect(lambda m: self.statusBar().showMessage(m, 4000))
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
        self.a_new = self._act(
            "New state machine", lambda: self.new_file(mode="fsm"), SK.New
        )
        self.a_new_bt = self._act(
            "New behaviour tree", lambda: self.new_file(mode="bt"), "Ctrl+Shift+N"
        )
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
        self.a_add_node = self._act(
            "＋ Node", self._add_node_menu, "A", "Add a node (A)", view_only=True
        )
        self.a_layout = self._act(
            "Auto-layout",
            self.auto_layout,
            "L",
            "Arrange the tree top-down (L)",
            view_only=True,
        )
        self.a_on_finish = self._act(
            "Restart tree when it finishes",
            None,
            tip="Checked: tick the tree again from scratch after the root succeeds "
            "or fails.  Unchecked: stop ticking and hold the outputs.",
        )
        self.a_on_finish.setCheckable(True)
        self.a_on_finish.setChecked(True)
        self.a_on_finish.toggled.connect(self._set_on_finish)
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
            "Check", self.show_issues, "Ctrl+K", "Check the state machine / tree for errors"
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
            self.a_new_bt,
            self.a_open,
            None,
            self.a_save,
            self.a_save_as,
            None,
            self.a_quit,
        ):
            m.addSeparator() if a is None else m.addAction(a)
        m = mb.addMenu("&Edit")
        for a in (
            self.a_add,
            self.a_add_node,
            self.a_rename,
            self.a_del,
            None,
            self.a_on_finish,
            None,
            self.a_check,
        ):
            m.addSeparator() if a is None else m.addAction(a)
        m = mb.addMenu("&View")
        m.addAction(self.a_fit)
        m.addAction(self.a_layout)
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
            self.a_add_node,
            self.a_del,
            None,
            self.a_fit,
            self.a_layout,
            self.a_check,
            None,
            self.a_live,
        ):
            tb.addSeparator() if a is None else tb.addAction(a)

    # mode ---------------------------------------------------------------
    def set_mode(self, mode: str):
        """Switch the canvas, inspector and actions between state machine and tree."""
        self.mode = mode
        fsm = mode == "fsm"
        self.scene = self.fsm_scene if fsm else self.bt_scene
        self.doc.scene = self.scene
        self.doc.builtins = FSM_BUILTINS if fsm else BT_BUILTINS
        if self.view.scene() is not self.scene:
            self.view.setScene(self.scene)
        for a in (self.a_add,):
            a.setVisible(fsm)
            a.setEnabled(fsm)
        for a in (self.a_add_node, self.a_layout, self.a_on_finish):
            a.setVisible(not fsm)
            a.setEnabled(not fsm)
        self.inspector.set_mode(mode)
        self.live.set_mode(mode)

    @property
    def app_title(self):
        kind = "State machine" if self.mode == "fsm" else "Behaviour tree"
        return f"Orchestration Editor · {kind}"

    def _default_name(self):
        if self.path is None:
            return "StateMachine" if self.mode == "fsm" else "BehaviorTree"
        name = self.path.name
        for ext in (".bt.xml", ".scxml", ".xml"):
            if name.endswith(ext):
                return name[: -len(ext)]
        return self.path.stem

    # state helpers ------------------------------------------------------
    def set_dirty(self, *_):
        if self._loading:
            return
        if not self.dirty:
            self.dirty = True
            self._update_title()
        self._update_status()

    def _update_title(self):
        untitled = "untitled.scxml" if self.mode == "fsm" else "untitled.bt.xml"
        name = self.path.name if self.path else untitled
        self.setWindowTitle(f"{name}{' •' if self.dirty else ''} — {self.app_title}")

    def _update_status(self):
        sc = self.scene
        counts = (
            f"{len(sc.states)} states   ·   {len(sc.transitions)} transitions"
            if self.mode == "fsm"
            else f"{len(sc.nodes)} nodes   ·   {len(sc.edges)} links"
        )
        self.status_file.setText(
            f"{self.path or 'unsaved'}   ·   {counts}   ·   {len(self.doc.signals)} signals"
        )
        issues = self.validate()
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
        sel = [
            i
            for i in self.scene.selectedItems()
            if isinstance(i, (StateItem, BtNodeItem))
        ]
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

    def prompt_rename(self, item):
        if isinstance(item, BtNodeItem):
            new, ok = QtWidgets.QInputDialog.getText(
                self, "Rename node", "Node name:", text=item.data.name
            )
            if ok:
                self.rename_node(item, new.strip())
            return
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

    # behaviour tree editing ---------------------------------------------
    def _node_type_menu(self, menu: QtWidgets.QMenu, callback):
        """Fill ``menu`` with the node types, grouped by category."""
        for title, types in (
            ("Control", BT_CONTROL),
            ("Decorator", BT_DECORATOR),
            ("Leaf", BT_LEAF),
        ):
            menu.addSection(title)
            for t in types:
                a = menu.addAction(f"{BT_GLYPH[t]}  {t}", lambda t=t: callback(t))
                a.setToolTip(BT_HELP[t])
        menu.setToolTipsVisible(True)
        return menu

    def _add_node_menu(self):
        """Pop up the node-type menu at the mouse (or the view centre)."""
        vp = self.view.viewport()
        local = vp.mapFromGlobal(QtGui.QCursor.pos())
        inside = vp.rect().contains(local)
        pos = self.view.mapToScene(local) if inside else None
        sel = [i for i in self.scene.selectedItems() if isinstance(i, BtNodeItem)]
        parent = sel[0] if len(sel) == 1 and sel[0].max_children else None
        if parent is not None and len(parent.child_edges) >= parent.max_children:
            parent = None
        m = QtWidgets.QMenu(self)
        if parent is not None:
            m.addSection(f"Add child of '{parent.data.name}'")
        self._node_type_menu(
            m,
            lambda t: self.add_node(
                t,
                None if parent else (pos - QPointF(BT_NODE_W / 2, 17) if pos else None),
                parent,
            ),
        )
        m.exec(QtGui.QCursor.pos() if inside else self.mapToGlobal(self.rect().center()))

    def add_node(self, t: str, pos: QPointF | None = None, parent=None) -> BtNodeItem:
        sc = self.bt_scene
        if parent is not None:
            kids = parent.children()
            x = (kids[-1].x() + BT_NODE_W + 40) if kids else parent.x()
            pos = QPointF(x, parent.y() + parent._h + 80)
        elif pos is None:
            pos = self.view.mapToScene(self.view.viewport().rect().center()) - QPointF(
                BT_NODE_W / 2, 40
            )
        while any((n.pos() - pos).manhattanLength() < 30 for n in sc.nodes):
            pos += QPointF(30, 30)
        item = sc.add_node(BtNodeData(t, sc.unique_name(t), pos.x(), pos.y()))
        if parent is not None and not sc.connect_error(parent, item):
            sc.add_edge(parent, item)
        sc.clearSelection()
        item.setSelected(True)
        self.set_dirty()
        return item

    def rename_node(self, item: BtNodeItem, new: str) -> bool:
        if new == item.data.name:
            return True
        if not new or "," in new:
            self.statusBar().showMessage("Node names must be non-empty without ','", 4000)
            return False
        if any(n.data.name == new for n in self.bt_scene.nodes if n is not item):
            self.statusBar().showMessage(f"A node named '{new}' already exists", 4000)
            return False
        item.data.name = new
        item.refresh()
        self.set_dirty()
        self._selection_changed()
        return True

    def set_root(self, item):
        self.bt_scene.set_root(item)
        self.set_dirty()
        self._selection_changed()

    def auto_layout(self):
        self.bt_scene.auto_layout()
        self.set_dirty()
        QtCore.QTimer.singleShot(0, self.view.fit_all)

    def _set_on_finish(self, restart: bool):
        new = "restart" if restart else "hold"
        if new != self.bt_on_finish:
            self.bt_on_finish = new
            self.set_dirty()

    def _bt_context_menu(self, m: QtWidgets.QMenu, item, scene_pos: QPointF):
        if isinstance(item, BtNodeItem):
            m.addAction("Rename…", lambda: self.prompt_rename(item))
            a = m.addAction("Set as root", lambda: self.set_root(item))
            a.setEnabled(not item.is_root)
            if item.max_children:
                sub = self._node_type_menu(
                    m.addMenu("Add child"), lambda t: self.add_node(t, parent=item)
                )
                sub.setEnabled(len(item.child_edges) < item.max_children)
            if item.parent_edge is not None:
                m.addAction(
                    "Detach from parent",
                    lambda: (
                        self.bt_scene.remove_items([item.parent_edge]),
                        self.set_dirty(),
                    ),
                )
            m.addSeparator()
            m.addAction("Delete node", self.delete_selected)
        elif isinstance(item, BtEdgeItem):
            m.addAction("Remove link", self.delete_selected)
        else:
            self._node_type_menu(
                m.addMenu("Add node here"),
                lambda t: self.add_node(t, scene_pos - QPointF(BT_NODE_W / 2, 17)),
            )
            m.addAction(self.a_layout)
            m.addAction(self.a_fit)

    def _context_menu(self, item, scene_pos: QPointF, global_pos):
        m = QtWidgets.QMenu(self)
        if self.mode == "bt":
            self._bt_context_menu(m, item, scene_pos)
        elif isinstance(item, StateItem):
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
        sc = self.fsm_scene
        dim = any(s.data.name == name for s in sc.states)
        for s in sc.states:
            s.set_active(s.data.name == name, dim_others=dim)
        for t in sc.transitions:
            t.setOpacity(StateItem.DIM_OPACITY if (dim and not t.is_live) else 1.0)

    # files --------------------------------------------------------------
    def export_tree(self) -> BehaviorTree:
        return self.bt_scene.export_tree(
            self._default_name(), self.doc.signals, self.bt_on_finish
        )

    def validate(self) -> list[str]:
        if self.mode == "fsm":
            return validate_machine(self.export_machine())
        return validate_tree(self.export_tree())

    def export_machine(self) -> Machine:
        sc = self.fsm_scene
        trans = []
        for t in sc.transitions:
            d = copy.copy(t.data)
            d.source, d.target = t.src.data.name, t.dst.data.name
            trans.append(d)
        name = self._default_name()
        return Machine(
            name,
            self.doc.signals,
            [s.data for s in sc.states],
            trans,
            sc.initial.data.name if sc.initial else None,
        )

    def load_tree(self, tree: BehaviorTree):
        self._loading = True
        self.live.reset()
        self.fsm_scene.clear_all()
        self.bt_scene.clear_all()
        self.set_mode("bt")
        self.doc.signals = tree.signals
        self.bt_on_finish = tree.on_finish
        self.a_on_finish.blockSignals(True)
        self.a_on_finish.setChecked(tree.on_finish != "hold")
        self.a_on_finish.blockSignals(False)
        self.bt_scene.load_tree(tree)
        self._finish_load()

    def _finish_load(self):
        self.doc.signals_changed.emit()
        self._loading = False
        self.dirty = False
        self._update_title()
        self._update_status()
        self.inspector.show_item(None)
        QtCore.QTimer.singleShot(0, self.view.fit_all)

    def load_machine(self, m: Machine):
        self._loading = True
        self.live.reset()
        self.bt_scene.clear_all()
        self.fsm_scene.clear_all()
        self.set_mode("fsm")
        self.doc.signals = m.signals
        by_name = {}
        for st in m.states:
            by_name[st.name] = self.scene.add_state(st)
        self.scene.set_initial(by_name.get(m.initial))
        for tr in m.transitions:
            self.scene.add_transition(by_name[tr.source], by_name[tr.target], tr)
        self._finish_load()

    def maybe_save(self) -> bool:
        if not self.dirty:
            return True
        r = QtWidgets.QMessageBox.question(
            self,
            "Unsaved changes",
            "Save changes to the current "
            + ("state machine?" if self.mode == "fsm" else "behaviour tree?"),
            QtWidgets.QMessageBox.StandardButton.Save
            | QtWidgets.QMessageBox.StandardButton.Discard
            | QtWidgets.QMessageBox.StandardButton.Cancel,
        )
        if r == QtWidgets.QMessageBox.StandardButton.Save:
            return self.save()
        return r == QtWidgets.QMessageBox.StandardButton.Discard

    def new_file(self, confirm=True, mode="fsm"):
        if confirm and not self.maybe_save():
            return
        self.path = None
        if mode == "fsm":
            self.load_machine(Machine())
        else:
            self.load_tree(BehaviorTree())

    def open_file(self, path=None):
        if not self.maybe_save():
            return
        if not path:
            path, _ = QtWidgets.QFileDialog.getOpenFileName(
                self,
                "Open state machine or behaviour tree",
                "",
                "State machines & behaviour trees (*.scxml *.xml);;"
                "SCXML (*.scxml);;Behaviour trees (*.bt.xml *.xml);;All files (*)",
            )
            if not path:
                return
        try:
            kind = file_kind(path)
            m, warnings = read_scxml(path) if kind == "fsm" else read_bt(path)
        except Exception as e:
            QtWidgets.QMessageBox.critical(
                self, "Could not open file", f"{path}\n\n{e}"
            )
            return
        self.path = Path(path)
        self.load_machine(m) if kind == "fsm" else self.load_tree(m)
        if warnings:
            QtWidgets.QMessageBox.warning(
                self, "Imported with warnings", "\n".join(warnings)
            )

    def save(self) -> bool:
        if self.path is None:
            return self.save_as()
        try:
            if self.mode == "fsm":
                write_scxml(self.path, self.export_machine())
            else:
                write_bt(self.path, self.export_tree())
        except Exception as e:
            QtWidgets.QMessageBox.critical(self, "Could not save", str(e))
            return False
        self.dirty = False
        self._update_title()
        self._update_status()
        self.statusBar().showMessage(f"Saved {self.path}", 3000)
        return True

    def save_as(self) -> bool:
        fsm = self.mode == "fsm"
        start = str(self.path) if self.path else (
            "state_machine.scxml" if fsm else "behavior_tree.bt.xml"
        )
        path, _ = QtWidgets.QFileDialog.getSaveFileName(
            self,
            "Save state machine" if fsm else "Save behaviour tree",
            start,
            "SCXML (*.scxml)" if fsm else "Behaviour tree (*.bt.xml *.xml)",
        )
        if not path:
            return False
        if fsm and not path.endswith((".scxml", ".xml")):
            path += ".scxml"
        elif not fsm and not path.endswith(".xml"):
            path += ".bt.xml"
        self.path = Path(path)
        return self.save()

    def show_issues(self):
        issues = self.validate()
        what = "State machine" if self.mode == "fsm" else "Behaviour tree"
        if issues:
            QtWidgets.QMessageBox.warning(
                self, f"{what} issues", "\n".join(f"• {i}" for i in issues)
            )
        else:
            QtWidgets.QMessageBox.information(self, what, "No issues found.")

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

    d = Path(tempfile.mkdtemp(prefix="orchestration_editor_"))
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


# =============================================================================
# Web view (--web): a read-only live view in the browser, e.g. over Tailscale
# =============================================================================
WEB_PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Orchestration live view</title>
<style>
:root { --bg:#282a36; --bg2:#21222c; --bg3:#191a21; --line:#44475a; --fg:#f8f8f2;
        --muted:#6272a4; --purple:#bd93f9; --yellow:#f1fa8c; --orange:#ffb86c;
        --green:#50fa7b; --cyan:#8be9fd; --red:#ff5555; }
* { box-sizing:border-box; }
body { margin:0; background:var(--bg); color:var(--fg); font:14px system-ui, sans-serif;
       display:flex; flex-direction:column; height:100vh; overflow:hidden; }
header { background:var(--bg3); padding:8px 16px; display:flex; gap:16px; align-items:baseline;
         flex-wrap:wrap; }
header h1 { font-size:15px; margin:0; color:var(--purple); }
header .muted { color:var(--muted); font-size:12px; }
header .spacer { flex:1; }
header button { background:var(--line); color:var(--fg); border:0; border-radius:6px;
                padding:5px 12px; font-size:13px; }
header button.on { background:var(--orange); color:var(--bg); font-weight:bold; }
body.nopanel aside { display:none; }
main { flex:1; display:flex; min-height:0; }
#view { flex:1; position:relative; overflow:hidden; touch-action:none; cursor:grab; }
#stage { position:absolute; left:0; top:0; transform-origin:0 0; }
#stage svg { display:block; }
#tools { position:absolute; right:12px; bottom:12px; display:flex; gap:6px; }
#tools button { background:var(--line); color:var(--fg); border:0; border-radius:6px;
                padding:8px 12px; font-size:15px; }
#tools button.on { background:var(--orange); color:var(--bg); font-weight:bold; }
#stage.smooth { transition: transform 0.45s ease; }
aside { width:340px; background:var(--bg2); border-left:1px solid var(--line); overflow:auto;
        padding:12px 16px; }
h2 { font-size:11px; letter-spacing:1px; color:var(--purple); margin:16px 0 6px; }
.big { font-size:20px; font-weight:bold; color:var(--yellow); word-break:break-word; }
.kv { display:grid; grid-template-columns:auto 1fr; gap:3px 12px; font-size:13px; }
.kv .k { color:var(--muted); }
table { width:100%; border-collapse:collapse; font:12px monospace; }
td { padding:3px 4px; vertical-align:top; word-break:break-all; }
tr:nth-child(odd) td { background:#2f3141; }
td:first-child { white-space:nowrap; word-break:normal; }
.in { color:var(--cyan); } .out { color:var(--green); }
#warn { color:var(--orange); white-space:pre-wrap; font-size:12px; }
#history { font:12px monospace; color:var(--fg); white-space:pre; }
@media (max-width: 800px) {
  main { flex-direction:column; }
  #view { flex:none; height:62vh; }
  aside { width:auto; border-left:0; border-top:1px solid var(--line); flex:1; }
}
</style></head>
<body>
<header><h1 id="title">Orchestration live view</h1>
  <span class="muted" id="file"></span><span class="muted" id="conn"></span>
  <span class="spacer"></span>
  <button id="livebtn" title="Follow the running simulation">&#9679; Live</button>
  <button id="panelbtn" title="Show / hide the side panel">Panel</button></header>
<main>
  <div id="view"><div id="stage"></div>
    <div id="tools"><button id="zin">+</button><button id="zout">&minus;</button>
    <button id="fit">Fit</button><button id="follow" title="Keep the active state in view">Follow</button></div></div>
  <aside>
    <div class="kv"><span class="k" id="lab1">Active</span><span class="big" id="active">&mdash;</span>
      <span class="k" id="lab2"></span><span id="second">&mdash;</span>
      <span class="k">Sim time</span><span id="time">&mdash;</span>
      <span class="k">Updated</span><span id="age">&mdash;</span>
      <span class="k">System</span><span id="system">&mdash;</span></div>
    <div id="warn"></div>
    <h2>INPUTS</h2><table id="inputs"></table>
    <h2>OUTPUTS</h2><table id="outputs"></table>
    <h2>HISTORY</h2><div id="history"></div>
    <h2>SOURCE</h2><div class="muted" id="live"></div>
  </aside>
</main>
<script>
const view = document.getElementById('view'), stage = document.getElementById('stage');
let version = -1, scale = 1, tx = 0, ty = 0, size = [1, 1], fitted = false;
const apply = () => stage.style.transform = `translate(${tx}px,${ty}px) scale(${scale})`;
function fit() {
  const w = view.clientWidth, h = view.clientHeight;
  if (!w || !h) return;
  scale = Math.min(w / size[0], h / size[1]) * 0.96;
  tx = (w - size[0] * scale) / 2; ty = (h - size[1] * scale) / 2; apply();
}
const refit = () => requestAnimationFrame(() => following && focus ? follow() : fit());
let following = false, focus = null;
function setFollow(on) {
  following = on; document.getElementById('follow').classList.toggle('on', on);
  if (on) follow();
}
function follow() {  // centre the active state, zoomed in so it is easy to read
  if (!focus) return;
  const w = view.clientWidth, h = view.clientHeight, [fx, fy, fw, fh] = focus;
  const fitScale = Math.min(w / size[0], h / size[1]) * 0.96;
  scale = Math.max(fitScale, Math.min(1.6, 0.45 * w / fw, 0.45 * h / fh));
  tx = w / 2 - (fx + fw / 2) * scale; ty = h / 2 - (fy + fh / 2) * scale;
  stage.classList.add('smooth'); apply();
  setTimeout(() => stage.classList.remove('smooth'), 500);
}
document.getElementById('follow').onclick = () => setFollow(!following);
let panel = localStorage.getItem('panel') !== 'off';
function showPanel(on) {
  panel = on; document.body.classList.toggle('nopanel', !on);
  document.getElementById('panelbtn').classList.toggle('on', on);
  try { localStorage.setItem('panel', on ? 'on' : 'off'); } catch (e) {}
  refit();
}
document.getElementById('panelbtn').onclick = () => showPanel(!panel);
showPanel(panel);
let live = true;
document.getElementById('livebtn').onclick = async () => {
  live = !live; document.getElementById('livebtn').classList.toggle('on', live);
  await fetch('live?on=' + (live ? 1 : 0), {cache:'no-store'}); tick();
};
function zoom(f, cx, cy) {
  const r = view.getBoundingClientRect();
  cx = cx ?? r.width / 2; cy = cy ?? r.height / 2;
  tx = cx - (cx - tx) * f; ty = cy - (cy - ty) * f; scale *= f; apply();
}
view.addEventListener('wheel', e => { e.preventDefault(); setFollow(false);
  const r = view.getBoundingClientRect();
  zoom(Math.exp(-e.deltaY * 0.0015), e.clientX - r.left, e.clientY - r.top); }, {passive:false});
const pts = new Map(); let pinch = null;
view.addEventListener('pointerdown', e => { view.setPointerCapture(e.pointerId);
  pts.set(e.pointerId, [e.clientX, e.clientY]); pinch = null; });
view.addEventListener('pointermove', e => {
  if (!pts.has(e.pointerId)) return;
  const [px, py] = pts.get(e.pointerId); pts.set(e.pointerId, [e.clientX, e.clientY]);
  if (Math.abs(e.clientX - px) + Math.abs(e.clientY - py) > 0) setFollow(false);
  if (pts.size === 1) { tx += e.clientX - px; ty += e.clientY - py; apply(); return; }
  const [a, b] = [...pts.values()], d = Math.hypot(a[0] - b[0], a[1] - b[1]);
  const r = view.getBoundingClientRect();
  if (pinch) zoom(d / pinch, (a[0] + b[0]) / 2 - r.left, (a[1] + b[1]) / 2 - r.top);
  pinch = d; });
['pointerup', 'pointercancel'].forEach(t => view.addEventListener(t, e => {
  pts.delete(e.pointerId); pinch = null; }));
view.addEventListener('dblclick', () => { setFollow(false); fit(); });
document.getElementById('fit').onclick = () => { setFollow(false); fit(); };
document.getElementById('zin').onclick = () => { setFollow(false); zoom(1.25); };
document.getElementById('zout').onclick = () => { setFollow(false); zoom(0.8); };
window.addEventListener('resize', refit);
const esc = s => String(s).replace(/[&<>]/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;'}[c]));
const rows = (id, cls, list) => document.getElementById(id).innerHTML =
  list.map(([k, v]) => `<tr><td class="${cls}">${esc(k)}</td><td>${esc(v)}</td></tr>`).join('');
const set = (id, v) => document.getElementById(id).textContent = v;
async function tick() {
  try {
    const s = await (await fetch('status.json', {cache:'no-store'})).json();
    set('conn', ''); set('title', s.title); set('file', s.file);
    live = s.live; document.getElementById('livebtn').classList.toggle('on', live);
    const nf = s.focus || null;
    const moved = JSON.stringify(nf) !== JSON.stringify(focus);
    focus = nf;
    set('lab1', s.labels[0]); set('lab2', s.labels[1]); set('active', s.active);
    set('second', s.second); set('time', s.sim_time); set('age', s.updated);
    set('system', s.system || '\\u2014'); set('warn', s.warnings); set('live', s.source);
    rows('inputs', 'in', s.inputs); rows('outputs', 'out', s.outputs);
    set('history', s.history.join('\\n'));
    if (s.version !== version) {
      const svg = await (await fetch('diagram.svg?v=' + s.version, {cache:'no-store'})).text();
      stage.innerHTML = svg.replace(/<\\?xml[^>]*>/, '');
      size = s.size; version = s.version;
      // Qt writes the size in mm: pin it to the pixel size the fit maths uses
      const el = stage.querySelector('svg');
      if (el) { el.setAttribute('width', size[0]); el.setAttribute('height', size[1]); }
      if (!fitted || s.refit) { refit(); fitted = true; }
    }
    if (following && focus && moved) follow();
  } catch (e) { set('conn', '(connection lost, retrying)'); }
}
tick(); setInterval(tick, 500);
</script></body></html>
"""


class _TextAsPathsPainter(QtGui.QPainter):
    """Draws all text as outlines, so the SVG looks the same on every device
    (no dependence on the viewer's fonts or its fallback for symbols like ⇢ ⏱)."""

    def drawText(self, *args):
        if len(args) == 2:  # (QPointF, text): baseline position
            pos, text = args
            self._fill_text(QPointF(pos), text)
            return
        rect, flags, text = QRectF(args[0]), int(args[1]), args[2]
        fm = QtGui.QFontMetricsF(self.font())
        A = Qt.AlignmentFlag
        w = fm.horizontalAdvance(text)
        if flags & A.AlignHCenter.value:
            x = rect.center().x() - w / 2
        elif flags & A.AlignRight.value:
            x = rect.right() - w
        else:
            x = rect.left()
        if flags & A.AlignVCenter.value:
            y = rect.center().y() + (fm.ascent() - fm.descent()) / 2
        elif flags & A.AlignBottom.value:
            y = rect.bottom() - fm.descent()
        else:
            y = rect.top() + fm.ascent()
        self._fill_text(QPointF(x, y), text)

    def _fill_text(self, pos, text):
        path = QtGui.QPainterPath()
        path.addText(pos, self.font(), text)  # uses the same font fallback as the editor
        self.fillPath(path, self.pen().color())


class WebView(QtCore.QObject):
    """Serves a read-only mirror of the editor's canvas (and Live panel) over HTTP.

    It shows whatever the editor currently has open, unsaved edits included.
    Rendering happens on the Qt thread (timer); the HTTP thread only hands out
    the latest SVG / status, so the two never touch Qt objects concurrently.
    """

    def __init__(self, main: "MainWindow", host: str, port: int):
        super().__init__()
        import threading
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

        self.main = main
        self._shown = None  # (file, mode) last sent: refit the browser view when it changes
        self._lock = threading.Lock()
        # the page's own live view, independent of the editor's Live toggle
        self.live = LivePanel(main, drives_canvas=False)
        self._want_live = True  # set from the HTTP thread, applied on the Qt thread
        self._svg, self._status, self._version = b"", b"{}", 0
        self._svgz = b""
        self._rect = QRectF()
        self._size, self._refit = [1, 1], False
        view = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                route, _, query = self.path.partition("?")
                if route == "/live":  # the page's Live toggle
                    with view._lock:
                        view._want_live = "on=1" in query
                    route = "/status.json"
                gz = "gzip" in self.headers.get("Accept-Encoding", "")
                with view._lock:
                    body, ctype = {
                        "/": (WEB_PAGE.encode(), "text/html; charset=utf-8"),
                        "/status.json": (view._status, "application/json"),
                        "/diagram.svg": (view._svgz if gz else view._svg, "image/svg+xml"),
                    }.get(route, (None, None))
                if body is None:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                if gz and route == "/diagram.svg":
                    self.send_header("Content-Encoding", "gzip")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *a):  # keep the terminal quiet
                pass

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.server.daemon_threads = True
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self._refresh)
        self.timer.start(500)
        self._refresh()

    def _render_svg(self) -> tuple[bytes, list]:
        from PySide6.QtSvg import QSvgGenerator

        sc = self.main.scene
        rect = QRectF()
        for it in sc.content_items():
            rect = rect.united(it.sceneBoundingRect())
        if rect.isEmpty():
            rect = QRectF(-200, -100, 400, 200)
        rect = rect.adjusted(-40, -40, 40, 40)
        self._rect = rect
        w, h = int(rect.width()), int(rect.height())
        buf = QtCore.QBuffer()
        buf.open(QtCore.QIODevice.OpenModeFlag.WriteOnly)
        gen = QSvgGenerator()
        gen.setOutputDevice(buf)
        gen.setSize(QtCore.QSize(w, h))
        gen.setViewBox(QtCore.QRect(0, 0, w, h))
        # draw with the page's own live highlighting and without the editor's
        # selection and dot grid; the editor's state is restored right after,
        # before Qt gets to repaint the editor (signals blocked: no side effects)
        m = self.main
        selected = sc.selectedItems()
        sc.blockSignals(True)
        for it in selected:
            it.setSelected(False)
        apply_live_visual(m, self.live.visual if self.live.timer.isActive() else None)
        sc.plain_background = True
        p = _TextAsPathsPainter(gen)
        sc.render(p, QRectF(0, 0, w, h), rect)
        p.end()
        sc.plain_background = False
        apply_live_visual(m, m.live.visual if m.a_live.isChecked() else None)
        for it in selected:
            it.setSelected(True)
        sc.blockSignals(False)
        return bytes(buf.data()), [w, h]

    def _focus_rect(self):
        """[x, y, w, h] in SVG pixels of what the page's live view highlights:
        the active state, or the running leaves of the tree."""
        v, m = self.live.visual, self.main
        items = []
        if v and v["mode"] == "fsm":
            items = [s for s in m.fsm_scene.states if s.data.name == v["active"]]
        elif v and v["mode"] == "bt":
            st = v["statuses"] or {}
            nodes = m.bt_scene.nodes
            items = [n for n in nodes if st.get(n.data.name) == BT_RUNNING and not n.max_children]
            items = items or [n for n in nodes if st.get(n.data.name)]
        if not items:
            return None
        r = QRectF()
        for it in items:
            r = r.united(it.sceneBoundingRect())
        o = self._rect.topLeft()
        return [r.x() - o.x(), r.y() - o.y(), r.width(), r.height()]

    def _collect_status(self) -> dict:
        L, m = self.live, self.main
        if not L.timer.isActive():
            return {
                "title": m.app_title,
                "file": str(m.path) if m.path else "unsaved",
                "live": False,
                "labels": ["Live", ""],
                "active": "off",
                "second": "",
                "sim_time": "—",
                "updated": "—",
                "system": "",
                "warnings": "",
                "source": "",
                "inputs": [],
                "outputs": [],
                "history": [],
            }
        def table(kind):
            tw = L.tables[kind]
            return [
                [tw.item(r, 0).text(), tw.item(r, 1).text()]
                for r in range(tw.rowCount())
                if tw.item(r, 0) and tw.item(r, 1)
            ]
        return {
            "focus": self._focus_rect(),
            "title": m.app_title,
            "file": str(m.path) if m.path else "unsaved",
            "live": True,
            "labels": [
                L.form.labelForField(L.l_state).text(),
                L.form.labelForField(L.l_in_state).text(),
            ],
            "active": L.l_state.text(),
            "second": L.l_in_state.text(),
            "sim_time": L.l_time.text(),
            "updated": L.l_age.text(),
            "system": L.system.currentText(),
            "warnings": L.warn.text() if not L.warn.isHidden() else "",
            "source": L.file_label.text(),
            "inputs": table("in"),
            "outputs": table("out"),
            "history": [L.history.item(i).text() for i in range(min(L.history.count(), 50))],
        }

    def _refresh(self):
        shown = (self.main.path, self.main.mode)
        if shown != self._shown:
            self._shown, self._refit = shown, True
            self.live.set_mode(self.main.mode)  # a different file: forget the old run
        with self._lock:
            want = self._want_live
        if want and not self.live.timer.isActive():
            self.live.start()
        elif not want and self.live.timer.isActive():
            self.live.stop()
        svg, size = self._render_svg()
        status = self._collect_status()
        with self._lock:
            if svg != self._svg:
                import gzip

                self._svg, self._size = svg, size
                self._svgz = gzip.compress(svg, compresslevel=5)
                self._version += 1
            status |= {"version": self._version, "size": self._size, "refit": self._refit}
            self._status = json.dumps(status).encode()
        self._refit = False


def main():
    app = QtWidgets.QApplication(sys.argv)
    app.setApplicationName("Orchestration Editor")
    apply_theme(app)
    ap = argparse.ArgumentParser(
        description="State machine (SCXML) and behaviour tree editor"
    )
    ap.add_argument("file", nargs="?", help=".scxml or .bt.xml file to open")
    ap.add_argument(
        "--bt", action="store_true", help="start with a new behaviour tree"
    )
    ap.add_argument(
        "--live",
        nargs="?",
        const="",
        metavar="VALUES_JSON",
        help="start in live view; optionally the drake_probe values file "
        "(default: newest in ~/.cache/drake_diagram_viewer)",
    )
    ap.add_argument(
        "--web",
        action="store_true",
        help="also serve a read-only view of what is open in the editor (canvas + "
        "Live panel) on port PORT of this machine, e.g. http://localhost:PORT",
    )
    ap.add_argument("--port", type=int, default=8765, help="port for --web (default 8765)")
    args = ap.parse_args(app.arguments()[1:])
    w = MainWindow()
    if args.file:
        w.open_file(args.file)
    elif args.bt:
        w.new_file(confirm=False, mode="bt")
    if args.live is not None:
        if args.live:
            w.live.explicit_path = Path(args.live).expanduser()
        w.set_live(True)
    w.show()
    if args.web:
        try:
            # all interfaces (like Meshcat), so other devices can connect too,
            # e.g. over Tailscale: http://<this machine's Tailscale IP>:PORT
            web_view = WebView(w, "", args.port)  # noqa: F841 (keep alive)
        except OSError as e:
            print(f"--web: could not listen on port {args.port}: {e}")
        else:
            print(
                f"Web view: http://localhost:{args.port}  (mirrors the editor; other "
                f"devices: http://<this machine's address>:{args.port})",
                flush=True,
            )
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
