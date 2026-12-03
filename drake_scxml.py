"""
Drake LeafSystem that runs a state machine straight from an SCXML file
written by orchestration_editor.py.

    from drake_scxml import ScxmlStateMachine
    fsm = builder.AddSystem(ScxmlStateMachine("machine.scxml", period=1e-3))

Everything is generated from the file:

* every ``dk:kind="input"``  signal becomes an input port,
* every ``dk:kind="output"`` signal becomes an output port,
* every ``dk:kind="variable"`` signal lives in the system's abstract state,
* two extra outputs report the active state: ``active_state`` (str, abstract)
  and ``active_state_index`` (vector of size 1, index in document order).

Port types
----------
bool                        -> abstract port, Value[bool]
int / float                 -> vector port of size 1
vector / list[bool] / list[int] -> vector port of dk:size (list[bool]: >0.5 is True)
string                      -> abstract port, Value[str]
RigidTransform              -> abstract port, Value[RigidTransform]
RotationMatrix              -> abstract port, Value[RotationMatrix]
custom                      -> abstract port, Value[object]

Pass ``abstract_ports=True`` (all signals) or ``abstract_ports={"name", ...}``
to get abstract ports for the vector-typed signals as well:

float -> Value[float]     int / vector / list[...] -> Value[object]

Unconnected input ports read as the signal's default value.  If any
transition uses ``event="..."``, an extra abstract input port ``events``
(Value[object], an iterable of event names active during the step) is added;
unconnected it means "no events".

Semantics
---------
The machine is stepped by a periodic unrestricted update (``period``).  On
each step the transitions of the active state are checked in document order;
the first whose ``cond`` is true (empty = always) and whose event (if any) is
present fires: its <assign> actions run, then the target's <onentry> assigns
run.  At most one transition fires per step.  Outputs are latched: they keep
the value of the last assignment and are computed from state only, so they
have no direct feedthrough from the inputs.

Expressions may use the signal names, ``t`` / ``context_time`` (both
``context.get_time()``), ``time_in_state``, ``np``,
``math``, ``RigidTransform``, ``RotationMatrix``, ``RollPitchYaw`` and a few
safe builtins (abs, min, max, all, any, len, round, sum, bool, int, float).
"""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from pydrake.common.value import AbstractValue, Value
from pydrake.math import RigidTransform, RollPitchYaw, RotationMatrix
from pydrake.systems.framework import BasicVector, EventStatus, LeafSystem

DK_NS = "urn:drake-scxml-editor:1"

VECTOR_TYPES = {"int", "float", "vector", "list[bool]", "list[int]"}
SIZED_TYPES = {"vector", "list[bool]", "list[int]"}
ABSTRACT_TYPES = {
    "bool": bool,
    "string": str,
    "RigidTransform": RigidTransform,
    "RotationMatrix": RotationMatrix,
    "custom": object,
}
# Value[] type used when a normally vector-valued signal is forced abstract.
# (pydrake has no Value[int]; AbstractValue.Make(1) also gives Value[object].)
SCALAR_ABSTRACT_TYPES = {"float": float}

_SAFE_BUILTINS = {
    f.__name__: f for f in (abs, min, max, all, any, len, round, sum, bool, int, float)
}
_EVAL_GLOBALS = {
    "__builtins__": _SAFE_BUILTINS,
    "np": np,
    "math": math,
    "RigidTransform": RigidTransform,
    "RotationMatrix": RotationMatrix,
    "RollPitchYaw": RollPitchYaw,
    "True": True,
    "False": False,
    "None": None,
}

BUILTIN_NAMES = ("t", "time_in_state", "context_time")
EXTRA_PORTS = ("active_state", "active_state_index", "events")


def _dk(a):
    return f"{{{DK_NS}}}{a}"


def _local(tag):
    return tag.rsplit("}", 1)[-1]


# =============================================================================
# Parsed model
# =============================================================================
@dataclass
class Signal:
    name: str
    kind: str  # input | output | variable
    type: str
    size: int
    default: object  # python value of the right type

    @property
    def is_vector(self):
        return self.type in VECTOR_TYPES

    @property
    def vector_size(self):
        return self.size if self.type in SIZED_TYPES else 1


@dataclass
class Expr:
    source: str
    code: object
    where: str

    def __call__(self, ns):
        try:
            return eval(self.code, _EVAL_GLOBALS, ns)
        except Exception as e:
            raise RuntimeError(
                f"{self.where}: error evaluating {self.source!r}: {e}"
            ) from e


@dataclass
class Assign:
    signal: str
    value: object = None  # constant (already converted), or
    expr: Expr | None = None  # expression evaluated at run time


@dataclass
class Transition:
    source: str
    target: str
    cond: Expr | None
    event: str
    actions: list[Assign] = field(default_factory=list)


@dataclass
class State:
    name: str
    onentry: list[Assign] = field(default_factory=list)
    transitions: list[Transition] = field(default_factory=list)


def _compile(src, where):
    return Expr(src, compile(src, f"<{where}>", "eval"), where)


def _value_from_json(t, v, size, where):
    """Convert a dk:default / dk:value JSON value to the runtime python value."""
    if t == "bool":
        return bool(v)
    if t == "int":
        return int(v)
    if t == "float":
        return float(v)
    if t == "string":
        return str(v)
    if t == "list[bool]":
        return [bool(x) for x in v]
    if t == "list[int]":
        return [int(x) for x in v]
    if t == "vector":
        return np.asarray(v, dtype=float).reshape(size)
    if t == "RigidTransform":
        return RigidTransform(
            RollPitchYaw(np.deg2rad(v["rpy_deg"])), np.asarray(v["xyz"], float)
        )
    if t == "RotationMatrix":
        return RotationMatrix(RollPitchYaw(np.deg2rad(v["rpy_deg"])))
    # custom: the value is a python expression string
    return _compile(str(v), where)({})


def _coerce(sig: Signal, v):
    """Make an evaluated expression result conform to the signal's type."""
    t = sig.type
    if t == "bool":
        return bool(v)
    if t == "int":
        return int(v)
    if t == "float":
        return float(v)
    if t == "string":
        return str(v)
    if t == "list[bool]":
        return [bool(x) for x in np.ravel(v)]
    if t == "list[int]":
        return [int(x) for x in np.ravel(v)]
    if t == "vector":
        a = np.asarray(v, dtype=float).ravel()
        if a.size == 1 and sig.size > 1:
            a = np.full(sig.size, a[0])
        if a.size != sig.size:
            raise ValueError(
                f"'{sig.name}' expects a vector of size {sig.size}, got {a.size}"
            )
        return a
    return v


def _to_vector(sig: Signal, v):
    a = np.asarray(v, dtype=float).ravel()
    if a.size != sig.vector_size:
        raise ValueError(f"'{sig.name}' expects size {sig.vector_size}, got {a.size}")
    return a


def _from_vector(sig: Signal, x):
    x = np.asarray(x, dtype=float)
    t = sig.type
    if t == "bool":
        return bool(x[0] > 0.5)
    if t == "int":
        return int(round(x[0]))
    if t == "float":
        return float(x[0])
    if t == "list[bool]":
        return [bool(v > 0.5) for v in x]
    if t == "list[int]":
        return [int(round(v)) for v in x]
    return x.copy()


def parse_data(signals: dict, d, builtins=BUILTIN_NAMES) -> Signal:
    """Parse one <data> element (SCXML or dk:data) into ``signals``."""
    name = d.get("id")
    if name in builtins:
        raise ValueError(f"data '{name}': name is reserved for a built-in")
    t = d.get(_dk("type"), "custom")
    size = max(1, int(d.get(_dk("size"), "1")))
    raw = d.get(_dk("default"))
    where = f"data '{name}'"
    if raw is not None:
        default = _value_from_json(t, json.loads(raw), size, where)
    else:  # plain SCXML: evaluate expr
        default = _compile(d.get("expr", "None"), where)({})
    sig = signals[name] = Signal(name, d.get(_dk("kind"), "variable"), t, size, default)
    return sig


def parse_assign(signals: dict, el, where, builtins=BUILTIN_NAMES) -> Assign:
    """Parse one <assign> element (SCXML or dk:assign)."""
    name = el.get("location", "")
    if name in builtins:
        raise ValueError(f"{where}: cannot assign built-in '{name}'")
    sig = signals.get(name)
    if sig is None:
        raise ValueError(f"{where}: assigns undeclared signal '{name}'")
    if sig.kind == "input":
        raise ValueError(f"{where}: cannot assign input '{name}'")
    where = f"{where}, '{name}'"
    raw = el.get(_dk("value"))
    if el.get(_dk("mode")) == "const" and raw is not None:
        return Assign(
            name, value=_value_from_json(sig.type, json.loads(raw), sig.size, where)
        )
    return Assign(name, expr=_compile(el.get("expr", "None"), where))


class ScxmlModel:
    """Plain-python parse of an SCXML file (no Drake / Qt dependencies)."""

    def __init__(self, path):
        root = ET.parse(path).getroot()
        if _local(root.tag) != "scxml":
            raise ValueError(f"{path}: root element is not <scxml>")
        self.name = root.get("name") or Path(path).stem
        self.signals: dict[str, Signal] = {}

        for dm in (c for c in root if _local(c.tag) == "datamodel"):
            for d in (c for c in dm if _local(c.tag) == "data"):
                self._parse_data(d)

        self.states: dict[str, State] = {}
        for el in (c for c in root if _local(c.tag) in ("state", "final")):
            st = State(el.get("id"))
            for c in el:
                tag = _local(c.tag)
                if tag == "onentry":
                    st.onentry += [
                        self._parse_assign(a, f"state {st.name} onentry")
                        for a in c
                        if _local(a.tag) == "assign"
                    ]
                elif tag == "transition":
                    target = (c.get("target") or "").split()
                    if not target:
                        continue
                    where = f"transition {st.name} -> {target[0]}"
                    cond = c.get("cond", "").strip()
                    st.transitions.append(
                        Transition(
                            st.name,
                            target[0],
                            _compile(cond, where + " cond") if cond else None,
                            c.get("event", "").strip(),
                            [
                                self._parse_assign(a, where)
                                for a in c
                                if _local(a.tag) == "assign"
                            ],
                        )
                    )
                elif tag in ("state", "parallel", "final"):
                    raise ValueError(
                        f"Nested states are not supported (inside '{st.name}')"
                    )
            self.states[st.name] = st
        if not self.states:
            raise ValueError(f"{path}: no states")
        for st in self.states.values():
            for tr in st.transitions:
                if tr.target not in self.states:
                    raise ValueError(
                        f"Transition {tr.source} -> {tr.target}: unknown target"
                    )

        init = (root.get("initial") or "").split()
        self.initial = init[0] if init else next(iter(self.states))
        if self.initial not in self.states:
            raise ValueError(f"Initial state '{self.initial}' does not exist")
        self.uses_events = any(
            tr.event for st in self.states.values() for tr in st.transitions
        )

    def _parse_data(self, d):
        parse_data(self.signals, d)

    def _parse_assign(self, el, where):
        return parse_assign(self.signals, el, where)

    def of_kind(self, kind):
        return [s for s in self.signals.values() if s.kind == kind]


# =============================================================================
# Drake systems
# =============================================================================
class SignalSystem(LeafSystem):
    """Base for systems whose ports come from a list of :class:`Signal`.

    Declares one input port per input signal and one output port per output
    signal.  Subclasses keep their own abstract state; it must hold a dict
    with a ``"values"`` entry ({signal name: value} for outputs/variables),
    returned by :meth:`_runtime`.  Call :meth:`_declare_signal_ports` from
    ``__init__`` once ``self._state_index`` exists.
    """

    def __init__(self, signals: dict, abstract_ports=False, reserved=()):
        super().__init__()
        self._signals = signals
        if isinstance(abstract_ports, bool):
            self._abstract = set(signals) if abstract_ports else set()
        else:
            self._abstract = set(abstract_ports)
            unknown = self._abstract - set(signals)
            if unknown:
                raise ValueError(f"abstract_ports: unknown signal(s) {sorted(unknown)}")
        clash = set(reserved) & set(signals)
        if clash:
            raise ValueError(
                f"Signal name(s) {sorted(clash)} clash with built-in port names"
            )

    def _of_kind(self, kind):
        return [s for s in self._signals.values() if s.kind == kind]

    def _declare_input_ports(self):
        self._inputs = []
        for sig in self._of_kind("input"):
            if self._is_vector_port(sig):
                port = self.DeclareVectorInputPort(sig.name, sig.vector_size)
            else:
                port = self.DeclareAbstractInputPort(sig.name, self._make_value(sig))
            self._inputs.append((sig, port))

    def _declare_output_ports(self, ticket):
        for sig in self._of_kind("output"):
            if self._is_vector_port(sig):
                self.DeclareVectorOutputPort(
                    sig.name,
                    sig.vector_size,
                    self._make_vector_calc(sig),
                    prerequisites_of_calc=ticket,
                )
            else:
                self.DeclareAbstractOutputPort(
                    sig.name,
                    lambda s=sig: self._make_value(s),
                    self._make_abstract_calc(sig),
                    prerequisites_of_calc=ticket,
                )

    # ------------------------------------------------------------------ ports
    def _is_vector_port(self, sig):
        return sig.is_vector and sig.name not in self._abstract

    def _abstract_cls(self, sig):
        if sig.type in ABSTRACT_TYPES:
            return ABSTRACT_TYPES[sig.type]
        return SCALAR_ABSTRACT_TYPES.get(sig.type, object)

    def _make_value(self, sig):
        return Value[self._abstract_cls(sig)](sig.default)

    def _runtime(self, context):
        return context.get_abstract_state(self._state_index).get_value()

    def _default_values(self):
        return {s.name: s.default for s in self._signals.values() if s.kind != "input"}

    def get_value(self, context, name):
        """Current value of an output or variable."""
        return self._runtime(context)["values"][name]

    def _make_vector_calc(self, sig):
        def calc(context, out: BasicVector):
            out.SetFromVector(_to_vector(sig, self._runtime(context)["values"][sig.name]))

        return calc

    def _make_abstract_calc(self, sig):
        def calc(context, out):
            out.set_value(self._runtime(context)["values"][sig.name])

        return calc

    # --------------------------------------------------------------- stepping
    def _read_inputs(self, context):
        ns = {}
        for sig, port in self._inputs:
            if not port.HasValue(context):
                ns[sig.name] = sig.default
            elif self._is_vector_port(sig):
                ns[sig.name] = _from_vector(sig, port.Eval(context))
            else:
                ns[sig.name] = _coerce(sig, port.Eval(context))
        return ns

    def _run_assigns(self, assigns, ns, values):
        run_assigns(self._signals, assigns, ns, values)


def run_assigns(signals: dict, assigns, ns, values):
    """Run assignments in order; later ones see the results of earlier ones."""
    for a in assigns:
        v = a.value if a.expr is None else _coerce(signals[a.signal], a.expr(ns))
        values[a.signal] = v
        ns[a.signal] = v


class ScxmlStateMachine(SignalSystem):
    """See module docstring."""

    def __init__(self, scxml_path, period: float = 1e-3, abstract_ports=False):
        """
        abstract_ports: False (default) -> int/float/vector/list signals
            get vector ports (bool is always Value[bool]); True -> every signal gets an abstract port;
            or an iterable of signal names that should get abstract ports.
        """
        m = ScxmlModel(scxml_path)
        super().__init__(m.signals, abstract_ports, reserved=EXTRA_PORTS)
        self.model = m
        self.set_name(m.name)
        self.state_names = list(m.states)

        # --- inputs ---------------------------------------------------------
        self._declare_input_ports()
        self._events_port = (
            self.DeclareAbstractInputPort("events", Value[object](()))
            if m.uses_events
            else None
        )

        # --- state ----------------------------------------------------------
        # One abstract state holding the whole machine:
        # {"active": str, "entry_time": float, "values": {signal: value}}
        self._state_index = self.DeclareAbstractState(
            Value[object](self._default_fsm_state())
        )
        ticket = {self.abstract_state_ticket(self._state_index)}

        # --- outputs --------------------------------------------------------
        self._declare_output_ports(ticket)
        self.DeclareAbstractOutputPort(
            "active_state",
            lambda: Value[str](""),
            lambda ctx, out: out.set_value(self._fsm(ctx)["active"]),
            prerequisites_of_calc=ticket,
        )
        self.DeclareVectorOutputPort(
            "active_state_index",
            1,
            lambda ctx, out: out.SetFromVector(
                [self.state_names.index(self._fsm(ctx)["active"])]
            ),
            prerequisites_of_calc=ticket,
        )

        # --- events ---------------------------------------------------------
        self.DeclareInitializationUnrestrictedUpdateEvent(self._on_initialize)
        self.DeclarePeriodicUnrestrictedUpdateEvent(period, 0.0, self._on_step)

    # ------------------------------------------------------------------ state
    def _default_fsm_state(self):
        m = self.model
        values = self._default_values()
        # Pre-apply constant entry assignments of the initial state so the
        # default context already looks sensible before initialization.
        for a in m.states[m.initial].onentry:
            if a.expr is None:
                values[a.signal] = a.value
        return {"active": m.initial, "entry_time": 0.0, "values": values}

    def _fsm(self, context):
        return self._runtime(context)

    def get_active_state(self, context) -> str:
        return self._fsm(context)["active"]

    # --------------------------------------------------------------- stepping
    def _namespace(self, context, fsm):
        t = context.get_time()
        ns = dict(fsm["values"])
        ns.update(self._read_inputs(context))
        ns["t"] = t
        ns["context_time"] = context.get_time()
        ns["time_in_state"] = t - fsm["entry_time"]
        return ns

    def _enter(self, name, ns, values, t):
        ns["time_in_state"] = 0.0
        self._run_assigns(self.model.states[name].onentry, ns, values)
        return {"active": name, "entry_time": t, "values": values}

    def _on_initialize(self, context, state):
        fsm = {
            "active": self.model.initial,
            "entry_time": context.get_time(),
            "values": self._default_values(),
        }
        ns = self._namespace(context, fsm)
        new = self._enter(
            self.model.initial, ns, dict(fsm["values"]), context.get_time()
        )
        state.get_mutable_abstract_state(self._state_index).set_value(new)
        return EventStatus.Succeeded()

    def _on_step(self, context, state):
        fsm = self._fsm(context)
        ns = self._namespace(context, fsm)
        events = set()
        if self._events_port is not None and self._events_port.HasValue(context):
            ev = self._events_port.Eval(context)
            events = {ev} if isinstance(ev, str) else set(ev or ())

        for tr in self.model.states[fsm["active"]].transitions:
            if tr.event and tr.event not in events:
                continue
            if tr.cond is not None and not tr.cond(ns):
                continue
            values = dict(fsm["values"])
            self._run_assigns(tr.actions, ns, values)
            new = self._enter(tr.target, ns, values, context.get_time())
            state.get_mutable_abstract_state(self._state_index).set_value(new)
            return EventStatus.Succeeded()
        return EventStatus.DidNothing()


def load_system(path, period: float = 1e-3, **kw):
    """ScxmlStateMachine or BehaviorTreeSystem, depending on the file's root tag."""
    if _local(ET.parse(path).getroot().tag) == "scxml":
        return ScxmlStateMachine(path, period=period, **kw)
    from drake_bt import BehaviorTreeSystem

    return BehaviorTreeSystem(path, period=period, **kw)
