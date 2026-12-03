#!/usr/bin/env python3
"""
Bin picking orchestrated by a behaviour tree.

    python examples/behavior_tree/run_behavior_tree.py [tree.bt.xml] [options]

The same cell as the state machine example, after the clutter-clearing demo
of lecture 5 (Bin Picking) of MIT's Robotic Manipulation course: random YCB
objects are moved one by one from bin A to bin B and back, forever, using
antipodal grasps computed from six depth cameras.  All decisions are made by
``bin_picking.bt.xml`` (open it with ``python orchestration_editor.py``):

    Root (ReactiveFallback)
    ├── EmergencyStop   estop pressed?  -> Freeze where the arm is
    ├── Stopped         not started?    -> GoHome
    └── PickAndPlace
        ├── GoToScanPose, Scan
        ├── ChooseBin       same bin, else the other bin, else wait
        ├── Pick            Prepick, Descend, Close, GraspOK
        ├── Carry           Lift, Transfer (aborted as soon as it slips)
        └── Release

Open the Meshcat URL that is printed and use the buttons on the right:

* Start / Stop       toggles the ``start`` input (acts immediately)
* Emergency stop     toggles the ``estop`` input (the arm freezes)
* Stop simulation    ends the script (or press Ctrl+C)

With ``--debug`` the simulation publishes all port values through DrakeMap's
drake_probe; open this tree in the editor and press Ctrl+L (Live) to see the
running nodes follow the simulation.
"""

import argparse
import sys
from pathlib import Path

from pydrake.geometry import Rgba, StartMeshcat
from pydrake.systems.analysis import Simulator
from pydrake.systems.framework import DiagramBuilder

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[1]), str(HERE.parent / "common")]

from bin_picking import build_bin_picking_cell, connect_orchestrator  # noqa: E402
from drake_bt import BehaviorTreeSystem  # noqa: E402
from sim_tools import MeshcatToggles, StatusPrinter, add_common_arguments, run  # noqa: E402


def build_simulation(path, meshcat=None, period=0.01, start=False, objects=6, seed=None):
    """Returns (simulator, cell, behaviour tree)."""
    builder = DiagramBuilder()
    cell = build_bin_picking_cell(builder, meshcat, num_objects=objects, seed=seed)
    bt = builder.AddSystem(BehaviorTreeSystem(path, period=period))
    connect_orchestrator(builder, cell, bt)
    buttons = builder.AddNamedSystem(
        "buttons",
        MeshcatToggles(
            meshcat,
            {"start": "Start / Stop", "estop": "Emergency stop"},
            {"start": start},
        ),
    )
    for name in ("start", "estop"):
        builder.Connect(buttons.GetOutputPort(name), bt.GetInputPort(name))
    status = builder.AddNamedSystem(
        "status",
        StatusPrinter(
            meshcat,
            "running",
            {
                "Freeze": Rgba(0.95, 0.2, 0.2, 1),
                "GoHome": Rgba(1, 0.85, 0.2, 1),
                "WaitForObjects": Rgba(1, 0.85, 0.2, 1),
                "*": Rgba(0.3, 0.85, 0.3, 1),
            },
        ),
    )
    builder.Connect(bt.GetOutputPort("running_leaves"), status.get_input_port())
    diagram = builder.Build()
    simulator = Simulator(diagram)
    cell.initialize(simulator.get_mutable_context(), seed)
    return simulator, cell, bt


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("tree", nargs="?", default=HERE / "bin_picking.bt.xml")
    add_common_arguments(ap)
    args = ap.parse_args()

    meshcat = None if args.headless else StartMeshcat()
    simulator, cell, bt = build_simulation(
        args.tree, meshcat, args.period, args.start or args.headless, args.objects, args.seed
    )
    simulator.set_target_realtime_rate(0 if args.headless else args.rate)
    print(f"Behaviour tree '{bt.get_name()}' with {len(bt.model.nodes)} nodes")
    simulator.Initialize()
    if meshcat is not None:
        print(f"Open {meshcat.web_url()} and press 'Start / Stop'.")
    ctx = bt.GetMyContextFromRoot(simulator.get_context())

    def put_back(root_context):  # a helping hand for objects that fell out of the bins
        into = "A" if bt.get_value(ctx, "from_a") else "B"
        if n := cell.respawn_escaped(root_context, into):
            print(f"  ** {n} object(s) fell out; put back into bin {into}")

    run(
        simulator, meshcat, args, "bin_picking_bt", HERE,
        skip=cell.heavy_systems, on_step=put_back,
    )
    print(
        f"Moved {bt.get_value(ctx, 'picked')} object(s); "
        f"tree {bt.get_tree_status(ctx)}, running: {bt.running_leaves(ctx) or '-'}"
    )


if __name__ == "__main__":
    main()
