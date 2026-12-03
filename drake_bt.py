"""
Drake LeafSystem that runs a behaviour tree straight from a BehaviorTree.CPP
(v4) style XML file written by orchestration_editor.py.

    from drake_bt import BehaviorTreeSystem
    bt = builder.AddSystem(BehaviorTreeSystem("tree.bt.xml", period=1e-3))

Ports are generated from the file's ``<dk:datamodel>`` exactly like
:class:`drake_scxml.ScxmlStateMachine` does (same signal kinds and types, same
``abstract_ports`` option).  Three extra outputs report the tree's progress:

* ``tree_status``    vector(1): status the root returned on the last tick
* ``node_status``    vector(N): per node in document order, the status it
                     returned on the last tick (0 = not ticked)
* ``running_leaves`` abstract str: comma separated names of the RUNNING leaves
* ``node_status_packed`` vector(ceil(N/24)): ``node_status`` packed 2 bits per
                     node (node i in float i // 24, bits 2*(i % 24)); short
                     enough for tools that truncate long vectors (drake_probe)

Statuses: 0 IDLE, 1 RUNNING, 2 SUCCESS, 3 FAILURE.

File format
-----------
::

    <root BTCPP_format="4" main_tree_to_execute="Main"
          xmlns:dk="urn:drake-scxml-editor:1" dk:on_finish="restart">
      <dk:datamodel>
        <dk:data id="start" expr="False" dk:kind="input" dk:type="bool" dk:default="false"/>
      </dk:datamodel>
      <BehaviorTree ID="Main">
        <ReactiveSequence name="root">
          <Condition ID="Expr" name="StartPressed" dk:cond="start"/>
          <Action ID="Assign" name="SpinUp" dk:success="time_in_node &gt; 0.5"
                  dk:failure="" dk:timeout="">
            <dk:assign location="motor_speed" expr="1.0" dk:mode="const" dk:value="1.0"/>
          </Action>
        </ReactiveSequence>
      </BehaviorTree>
    </root>

Nodes
-----
Control:   Sequence, ReactiveSequence, Fallback, ReactiveFallback,
           Parallel(success_count=-1 (all), failure_count=1)
Decorator: Inverter, ForceSuccess, ForceFailure, Repeat(num_cycles=-1 (forever)),
           RetryUntilSuccessful(num_attempts=-1 (forever)), Timeout(msec)
Leaf:      Condition (dk:cond), Action (dk:assign children, dk:success,
           dk:failure, dk:timeout [s]), AlwaysSuccess, AlwaysFailure

Semantics
---------
The root is ticked once per periodic unrestricted update (``period``).

* Sequence / Fallback remember the running child and resume there.
  ReactiveSequence / ReactiveFallback re-tick from the first child every tick
  and halt a running child that is no longer reached.
* An Action starts when it is ticked while not RUNNING: its assignments run
  (in order, later ones see earlier ones) and ``time_in_node`` restarts at 0.
  Then, on that and every following tick: ``failure`` true -> FAILURE;
  ``timeout`` seconds exceeded -> FAILURE; ``success`` empty or true ->
  SUCCESS; otherwise RUNNING.
* A Condition returns SUCCESS if ``cond`` is true (or empty), else FAILURE.
* Repeat / RetryUntilSuccessful tick their child at most once per tick.
* When the root returns SUCCESS or FAILURE, the tree is reset and ticked again
  from scratch on the next step (``dk:on_finish="restart"``, the default), or
  it stops ticking and keeps its outputs (``dk:on_finish="hold"``).
* Outputs are latched, as in the state machine.

Expressions may use the signal names, ``t`` / ``context_time``,
``time_in_node`` (time since the Action started; 0 elsewhere) and the same
helpers as the state machine (np, math, RigidTransform, ...).
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

from pydrake.common.value import Value
from pydrake.systems.framework import EventStatus

from drake_scxml import (
    Assign,
    Expr,
    SignalSystem,
    _compile,
    _dk,
    _local,
    parse_assign,
    parse_data,
    run_assigns,
)

IDLE, RUNNING, SUCCESS, FAILURE = 0, 1, 2, 3
STATUS_NAMES = ("IDLE", "RUNNING", "SUCCESS", "FAILURE")

BT_BUILTIN_NAMES = ("t", "context_time", "time_in_node")
BT_EXTRA_PORTS = ("tree_status", "node_status", "running_leaves", "node_status_packed")
PACK = 24  # statuses per float of node_status_packed (48 bits: exact in a double)


def pack_statuses(statuses) -> list[float]:
    out = []
    for k in range(0, len(statuses), PACK):
        v = 0
        for j, st in enumerate(statuses[k : k + PACK]):
            v |= (int(st) & 3) << (2 * j)
        out.append(float(v))
    return out or [0.0]


def unpack_statuses(packed, n) -> list[int]:
    return [(int(packed[i // PACK]) >> (2 * (i % PACK))) & 3 for i in range(n)]

CONTROL = {"Sequence", "ReactiveSequence", "Fallback", "ReactiveFallback", "Parallel"}
DECORATOR = {
    "Inverter",
    "ForceSuccess",
    "ForceFailure",
    "Repeat",
    "RetryUntilSuccessful",
    "Timeout",
}
LEAF = {"Condition", "Action", "AlwaysSuccess", "AlwaysFailure"}
NODE_TYPES = CONTROL | DECORATOR | LEAF

# integer parameters per node type: name -> default
PARAMS = {
    "Parallel": {"success_count": -1, "failure_count": 1},
    "Repeat": {"num_cycles": -1},
    "RetryUntilSuccessful": {"num_attempts": -1},
    "Timeout": {"msec": 1000},
}


# =============================================================================
# Parsed model (no Drake dependencies beyond drake_scxml's helpers)
# =============================================================================
@dataclass
class Node:
    index: int  # pre-order / document order
    type: str
    name: str
    children: list["Node"] = field(default_factory=list)
    params: dict = field(default_factory=dict)
    cond: Expr | None = None  # Condition
    success: Expr | None = None  # Action
    failure: Expr | None = None  # Action
    timeout: float | None = None  # Action, seconds
    assigns: list[Assign] = field(default_factory=list)  # Action

    @property
    def is_leaf(self):
        return self.type in LEAF


def _node_type(el) -> str:
    tag = _local(el.tag)
    # <Action ID="Assign"> / <Condition ID="Expr"> are our generic leaves;
    # BT.CPP's explicit forms (<Sequence>, <AlwaysSuccess/> ...) use the tag.
    return tag


class BtModel:
    """Plain-python parse of a behaviour tree file."""

    def __init__(self, path):
        root = ET.parse(path).getroot()
        if _local(root.tag) != "root":
            raise ValueError(f"{path}: root element is not <root>")
        self.signals = {}
        for dm in (c for c in root if _local(c.tag) == "datamodel"):
            for d in (c for c in dm if _local(c.tag) == "data"):
                parse_data(self.signals, d, BT_BUILTIN_NAMES)

        trees = [c for c in root if _local(c.tag) == "BehaviorTree"]
        if not trees:
            raise ValueError(f"{path}: no <BehaviorTree>")
        main = root.get("main_tree_to_execute")
        tree = next((t for t in trees if t.get("ID") == main), trees[0])
        self.name = tree.get("ID") or Path(path).stem
        self.on_finish = root.get(_dk("on_finish"), "restart")
        if self.on_finish not in ("restart", "hold"):
            raise ValueError("dk:on_finish must be 'restart' or 'hold'")

        tops = [c for c in tree if _local(c.tag) in NODE_TYPES]
        if len(tops) != 1:
            raise ValueError(
                f"<BehaviorTree ID='{self.name}'> must have exactly one root node, "
                f"found {len(tops)}"
            )
        self.nodes: list[Node] = []
        self.root = self._parse_node(tops[0])

    def _parse_node(self, el) -> Node:
        t = _node_type(el)
        if t not in NODE_TYPES:
            raise ValueError(f"Unsupported node type <{t}>")
        n = Node(len(self.nodes), t, el.get("name") or el.get("ID") or t)
        self.nodes.append(n)
        where = f"{t} '{n.name}'"

        for p, default in PARAMS.get(t, {}).items():
            raw = el.get(p)
            try:
                n.params[p] = int(raw) if raw not in (None, "") else default
            except ValueError:
                raise ValueError(f"{where}: {p}={raw!r} is not an integer") from None

        def expr(attr):
            src = (el.get(_dk(attr)) or "").strip()
            return _compile(src, f"{where} {attr}") if src else None

        if t == "Condition":
            n.cond = expr("cond")
        elif t == "Action":
            n.success = expr("success")
            n.failure = expr("failure")
            raw = (el.get(_dk("timeout")) or "").strip()
            n.timeout = float(raw) if raw else None
            n.assigns = [
                parse_assign(self.signals, a, where, BT_BUILTIN_NAMES)
                for a in el
                if _local(a.tag) == "assign"
            ]

        kids = [c for c in el if _local(c.tag) in NODE_TYPES]
        others = [
            _local(c.tag)
            for c in el
            if _local(c.tag) not in NODE_TYPES and _local(c.tag) != "assign"
        ]
        if others:
            raise ValueError(f"{where}: unsupported child element(s) {others}")
        if t in LEAF and kids:
            raise ValueError(f"{where}: a leaf cannot have children")
        if t in DECORATOR and len(kids) != 1:
            raise ValueError(f"{where}: a decorator needs exactly one child")
        if t in CONTROL and not kids:
            raise ValueError(f"{where}: a control node needs at least one child")
        n.children = [self._parse_node(c) for c in kids]
        return n

    def of_kind(self, kind):
        return [s for s in self.signals.values() if s.kind == kind]


# =============================================================================
# Tick engine (pure python)
# =============================================================================
def fresh_memory(model: BtModel) -> list[dict]:
    return [_fresh() for _ in model.nodes]


def _fresh():
    return {"status": IDLE, "start": 0.0, "idx": 0, "count": 0, "done": {}}


class BtRunner:
    """Ticks a :class:`BtModel`.

    ``tick`` works on a *copy* of the memory and values it is given and
    returns them, so callers can keep the old ones (as Drake's state does).
    """

    def __init__(self, model: BtModel):
        self.model = model

    def tick(self, ns: dict, t: float, mem: list[dict], values: dict):
        """One tick of the whole tree.

        ns: names visible in expressions (values + inputs + t/context_time).
        Returns (root_status, mem, values, last) where ``last[i]`` is the status
        node i returned during this tick (IDLE if it was not ticked).
        """
        self._mem = [dict(m, done=dict(m["done"])) for m in mem]
        self._values = dict(values)
        self._ns = dict(ns)
        self._ns.setdefault("time_in_node", 0.0)
        self._t = t
        self._last = [IDLE] * len(self.model.nodes)
        status = self._tick(self.model.root)
        return status, self._mem, self._values, self._last

    # ------------------------------------------------------------------ helpers
    def reset(self, node: Node):
        """Halt ``node`` and its subtree (back to IDLE)."""
        self._mem[node.index] = _fresh()
        for c in node.children:
            self.reset(c)

    def _tick(self, n: Node) -> int:
        st = getattr(self, "_tick_" + n.type)(n, self._mem[n.index])
        # the handler may have reset its own memory; record the result
        self._mem[n.index]["status"] = st
        self._last[n.index] = st
        return st

    def _eval(self, e: Expr | None, time_in_node=0.0, empty=True) -> bool:
        if e is None:
            return empty
        self._ns["time_in_node"] = time_in_node
        return bool(e(self._ns))

    # ------------------------------------------------------------------ leaves
    def _tick_AlwaysSuccess(self, n, m):
        return SUCCESS

    def _tick_AlwaysFailure(self, n, m):
        return FAILURE

    def _tick_Condition(self, n, m):
        return SUCCESS if self._eval(n.cond) else FAILURE

    def _tick_Action(self, n, m):
        if m["status"] != RUNNING:
            m["start"] = self._t
            self._ns["time_in_node"] = 0.0
            run_assigns(self.model.signals, n.assigns, self._ns, self._values)
        tin = self._t - m["start"]
        if self._eval(n.failure, tin, empty=False):
            return FAILURE
        if n.timeout is not None and tin >= n.timeout:
            return FAILURE
        if self._eval(n.success, tin, empty=True):
            return SUCCESS
        return RUNNING

    # ------------------------------------------------------------------ control
    def _sequence(self, n, m, stop_on, reactive):
        """Sequence (stop_on=FAILURE) and Fallback (stop_on=SUCCESS)."""
        go_on = SUCCESS if stop_on == FAILURE else FAILURE
        start = 0 if reactive else m["idx"]
        for i in range(start, len(n.children)):
            c = n.children[i]
            st = self._tick(c)
            if st == RUNNING:
                # a reactive node halts any child after this one that was running
                for later in n.children[i + 1 :]:
                    if self._mem[later.index]["status"] == RUNNING:
                        self.reset(later)
                m["idx"] = i
                return RUNNING
            if st == stop_on:
                self.reset(n)
                return stop_on
            assert st == go_on
        self.reset(n)
        return go_on

    def _tick_Sequence(self, n, m):
        return self._sequence(n, m, FAILURE, reactive=False)

    def _tick_ReactiveSequence(self, n, m):
        return self._sequence(n, m, FAILURE, reactive=True)

    def _tick_Fallback(self, n, m):
        return self._sequence(n, m, SUCCESS, reactive=False)

    def _tick_ReactiveFallback(self, n, m):
        return self._sequence(n, m, SUCCESS, reactive=True)

    def _tick_Parallel(self, n, m):
        k = len(n.children)
        need_s = n.params["success_count"]
        need_s = k if need_s < 0 else min(need_s, k)
        need_f = n.params["failure_count"]
        need_f = k if need_f < 0 else min(need_f, k)
        done = m["done"]  # child index -> final status
        for i, c in enumerate(n.children):
            if i not in done:
                st = self._tick(c)
                if st != RUNNING:
                    done[i] = st
        ns = sum(1 for s in done.values() if s == SUCCESS)
        nf = sum(1 for s in done.values() if s == FAILURE)
        if ns >= need_s:
            self.reset(n)
            return SUCCESS
        if nf >= need_f or nf > k - need_s:
            self.reset(n)
            return FAILURE
        return RUNNING

    # ---------------------------------------------------------------- decorators
    def _tick_Inverter(self, n, m):
        st = self._tick(n.children[0])
        return {SUCCESS: FAILURE, FAILURE: SUCCESS}.get(st, st)

    def _tick_ForceSuccess(self, n, m):
        st = self._tick(n.children[0])
        return RUNNING if st == RUNNING else SUCCESS

    def _tick_ForceFailure(self, n, m):
        st = self._tick(n.children[0])
        return RUNNING if st == RUNNING else FAILURE

    def _tick_Repeat(self, n, m):
        c = n.children[0]
        st = self._tick(c)
        if st == RUNNING:
            return RUNNING
        if st == FAILURE:
            self.reset(n)
            return FAILURE
        count = m["count"] + 1
        self.reset(c)
        if 0 <= n.params["num_cycles"] <= count:
            self.reset(n)
            return SUCCESS
        self._mem[n.index]["count"] = count
        return RUNNING

    def _tick_RetryUntilSuccessful(self, n, m):
        c = n.children[0]
        st = self._tick(c)
        if st == RUNNING:
            return RUNNING
        if st == SUCCESS:
            self.reset(n)
            return SUCCESS
        count = m["count"] + 1
        self.reset(c)
        if 0 <= n.params["num_attempts"] <= count:
            self.reset(n)
            return FAILURE
        self._mem[n.index]["count"] = count
        return RUNNING

    def _tick_Timeout(self, n, m):
        if m["status"] != RUNNING:
            m["start"] = self._t
        if self._t - m["start"] >= n.params["msec"] / 1000.0:
            self.reset(n)
            return FAILURE
        st = self._tick(n.children[0])
        if st != RUNNING:
            self.reset(n)
        return st


# =============================================================================
# Drake system
# =============================================================================
class BehaviorTreeSystem(SignalSystem):
    """See module docstring."""

    def __init__(self, path, period: float = 1e-3, abstract_ports=False):
        m = BtModel(path)
        super().__init__(m.signals, abstract_ports, reserved=BT_EXTRA_PORTS)
        self.model = m
        self.runner = BtRunner(m)
        self.set_name(m.name)
        self.node_names = [n.name for n in m.nodes]

        self._declare_input_ports()
        # {"mem": [...], "values": {...}, "status": int, "last": [...], "finished": bool}
        self._state_index = self.DeclareAbstractState(
            Value[object](self._fresh_runtime())
        )
        ticket = {self.abstract_state_ticket(self._state_index)}
        self._declare_output_ports(ticket)
        self.DeclareVectorOutputPort(
            "tree_status",
            1,
            lambda ctx, out: out.SetFromVector([self._runtime(ctx)["status"]]),
            prerequisites_of_calc=ticket,
        )
        self.DeclareVectorOutputPort(
            "node_status",
            len(m.nodes),
            lambda ctx, out: out.SetFromVector(self._runtime(ctx)["last"]),
            prerequisites_of_calc=ticket,
        )
        self.DeclareVectorOutputPort(
            "node_status_packed",
            len(pack_statuses([0] * len(m.nodes))),
            lambda ctx, out: out.SetFromVector(pack_statuses(self._runtime(ctx)["last"])),
            prerequisites_of_calc=ticket,
        )
        self.DeclareAbstractOutputPort(
            "running_leaves",
            lambda: Value[str](""),
            lambda ctx, out: out.set_value(self.running_leaves(ctx)),
            prerequisites_of_calc=ticket,
        )
        self.DeclareInitializationUnrestrictedUpdateEvent(self._on_initialize)
        self.DeclarePeriodicUnrestrictedUpdateEvent(period, 0.0, self._on_step)

    def _fresh_runtime(self):
        n = len(self.model.nodes)
        return {
            "mem": fresh_memory(self.model),
            "values": self._default_values(),
            "status": IDLE,
            "last": [IDLE] * n,
            "finished": False,
        }

    # -------------------------------------------------------------- queries
    def get_tree_status(self, context) -> str:
        return STATUS_NAMES[self._runtime(context)["status"]]

    def get_node_status(self, context) -> dict:
        last = self._runtime(context)["last"]
        return {n.name: STATUS_NAMES[s] for n, s in zip(self.model.nodes, last)}

    def running_leaves(self, context) -> str:
        last = self._runtime(context)["last"]
        return ",".join(
            n.name for n in self.model.nodes if n.is_leaf and last[n.index] == RUNNING
        )

    # -------------------------------------------------------------- stepping
    def _on_initialize(self, context, state):
        state.get_mutable_abstract_state(self._state_index).set_value(
            self._fresh_runtime()
        )
        return EventStatus.Succeeded()

    def _on_step(self, context, state):
        rt = self._runtime(context)
        if rt["finished"]:
            return EventStatus.DidNothing()
        t = context.get_time()
        ns = dict(rt["values"])
        ns.update(self._read_inputs(context))
        ns["t"] = ns["context_time"] = t
        status, mem, values, last = self.runner.tick(ns, t, rt["mem"], rt["values"])
        finished = False
        if status in (SUCCESS, FAILURE):
            mem = fresh_memory(self.model)
            finished = self.model.on_finish == "hold"
        state.get_mutable_abstract_state(self._state_index).set_value(
            {
                "mem": mem,
                "values": values,
                "status": status,
                "last": last,
                "finished": finished,
            }
        )
        return EventStatus.Succeeded()
