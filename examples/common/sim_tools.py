"""
Helpers shared by the example scripts: Meshcat buttons as orchestrator inputs,
a status lamp, and the run loop (real time, or ``--debug`` with DrakeMap's
drake_probe so that orchestration_editor.py's Live view can follow along).
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

from pydrake.common.value import AbstractValue
from pydrake.geometry import Meshcat, Rgba, Sphere
from pydrake.math import RigidTransform
from pydrake.systems.framework import LeafSystem

REPO = Path(__file__).resolve().parents[2]


class MeshcatToggles(LeafSystem):
    """One Value[bool] output per Meshcat button; each click flips it."""

    def __init__(self, meshcat: Meshcat | None, buttons: dict[str, str], initial=None):
        """buttons: {output port name: button label}; initial: {port: bool}.

        Without Meshcat (headless runs) every output keeps its initial value."""
        super().__init__()
        initial = initial or {}
        for port, label in buttons.items():
            init = bool(initial.get(port, False))
            if meshcat is not None:
                meshcat.AddButton(label)
            self.DeclareAbstractOutputPort(
                port,
                lambda init=init: AbstractValue.Make(init),
                lambda ctx, out, label=label, init=init: out.set_value(
                    init
                    if meshcat is None
                    else (meshcat.GetButtonClicks(label) % 2 == 1) != init
                ),
            )


class StatusPrinter(LeafSystem):
    """Prints a string output (active state / running leaves) when it changes,
    and colours a status lamp above the robot in Meshcat."""

    def __init__(self, meshcat: Meshcat | None, title: str, colours: dict, period=0.02):
        super().__init__()
        self._meshcat, self._title, self._colours = meshcat, title, colours
        self._in = self.DeclareAbstractInputPort("status", AbstractValue.Make(""))
        self._last = None
        if meshcat is not None:
            meshcat.SetTransform("/orchestrator/lamp", RigidTransform([0, 0, 1.2]))
        self.DeclarePeriodicPublishEvent(period, 0.0, self._publish)

    def _publish(self, context):
        s = self._in.Eval(context)
        if s == self._last:
            return
        self._last = s
        print(f"  t = {context.get_time():8.3f} s  {self._title}: {s or '-'}", flush=True)
        if self._meshcat is not None:
            rgba = next(
                (c for key, c in self._colours.items() if key in s.split(",")),
                self._colours.get("*", Rgba(0.3, 0.8, 0.3, 1)),
            )
            self._meshcat.SetObject("/orchestrator/lamp", Sphere(0.05), rgba)


def add_common_arguments(ap: argparse.ArgumentParser):
    ap.add_argument("--duration", type=float, help="stop after this many simulated seconds")
    ap.add_argument("--period", type=float, default=0.01, help="orchestrator step [s]")
    ap.add_argument("--objects", type=int, default=6, help="number of YCB objects")
    ap.add_argument("--seed", type=int, help="random seed (objects, poses, grasps)")
    ap.add_argument("--start", action="store_true", help="start without pressing Start")
    ap.add_argument("--rate", type=float, default=1.0, help="target real-time rate")
    ap.add_argument("--headless", action="store_true", help="no Meshcat (implies --start)")
    ap.add_argument(
        "--debug",
        action="store_true",
        help="publish live port values with DrakeMap's drake_probe (for the editor's "
        "Live view, Ctrl+L, and the DrakeMap viewer) and write the system diagram SVG",
    )
    ap.add_argument(
        "--lightdebug",
        action="store_true",
        help="like --debug, but only publish the state machine's active state and its "
        "index (the behaviour tree's status): cheap, keeps the real-time rate steady",
    )
    ap.add_argument(
        "--debug-period", type=float, default=0.2, help="sim seconds between snapshots"
    )


def import_drake_probe():
    """drake_probe.py from $DRAKEMAP_DIR, the Python path, or a sibling DrakeMap checkout."""
    candidates = [os.environ.get("DRAKEMAP_DIR"), REPO.parent / "DrakeMap", REPO / "DrakeMap"]
    for c in candidates:
        if c and (Path(c) / "drake_probe.py").is_file() and str(c) not in sys.path:
            sys.path.insert(0, str(c))
    try:
        import drake_probe
    except ImportError:
        sys.exit(
            "--debug / --lightdebug need drake_probe.py from DrakeMap "
            "(https://github.com/pnagels2004/DrakeMap). Clone it next to this repository "
            "or set DRAKEMAP_DIR to its folder."
        )
    return drake_probe


def write_diagram_svg(diagram, path: Path):
    try:
        import pydot
    except ImportError:
        print("(pydot not installed: no system diagram SVG written)")
        return
    graph = pydot.graph_from_dot_data(diagram.GetGraphvizString(max_depth=1))[0]
    graph.write_svg(str(path))
    print(f"Wrote {path}  (open it with DrakeMap's visualizer.py)")


def run(simulator, meshcat: Meshcat | None, args, name: str, svg_dir: Path, skip=(),
        on_step=None, step=0.1):
    """Run until Meshcat's 'Stop simulation' button, Ctrl+C or --duration.

    ``on_step(context)`` is called between steps of ``step`` simulated seconds
    (e.g. to put back objects that fell out of the bins).

    With ``args.debug`` the port values of every system are published with
    DrakeMap's drake_probe every ``--debug-period`` simulated seconds, to
    ~/.cache/drake_diagram_viewer/<name>.values.json: the editor's Live view
    (Ctrl+L) and DrakeMap's viewer read that file.  ``skip`` lists systems
    whose ports must not be evaluated for that (cameras: rendering is slow).
    With ``args.lightdebug`` only the orchestrator's state (active_state and
    active_state_index, or the behaviour tree's status) is published, so the
    real-time rate does not dip.
    """
    context = simulator.get_mutable_context()
    end = args.duration if args.duration is not None else float("inf")
    publish = None
    light = getattr(args, "lightdebug", False)
    debug = args.debug or light
    if debug:
        probe = import_drake_probe()
        write_diagram_svg(simulator.get_system(), svg_dir / f"{name}.svg")
        path = probe.values_path(name)
        path.parent.mkdir(parents=True, exist_ok=True)
        what = "the orchestrator state" if light else "port values"
        print(f"[debug] publishing {what} every {args.debug_period:g} s to {path}")
        print("        open the orchestrator in orchestration_editor.py and press Ctrl+L")

        def publish():
            if light:
                data = probe.light_snapshot(simulator.get_system(), context)
            else:
                data = probe.snapshot(simulator.get_system(), context, skip)
            data["period"] = float(args.debug_period)
            tmp = path.with_name(path.name + ".tmp")
            tmp.write_text(json.dumps(data, default=str, separators=(",", ":")))
            os.replace(tmp, path)  # atomic, like drake_probe's own run_debug

        publish()
    if meshcat is not None:
        meshcat.AddButton("Stop simulation", "Escape")
    next_publish = context.get_time() + (args.debug_period if debug else 0)
    try:
        t = context.get_time()
        while t < end:
            if meshcat is not None and meshcat.GetButtonClicks("Stop simulation") > 0:
                break
            if on_step is not None:
                on_step(context)
            t = min(t + step, end)
            simulator.AdvanceTo(t)
            if publish is not None and t >= next_publish - 1e-9:
                publish()
                next_publish = t + args.debug_period
    except KeyboardInterrupt:
        pass
    if publish is not None:
        publish()
    if meshcat is not None:
        meshcat.DeleteButton("Stop simulation")
    print(f"Stopped at t = {context.get_time():.2f} s")
