#!/usr/bin/env python3
"""
Bin picking orchestrated by a state machine.

    python examples/state_machine/run_state_machine.py [machine.scxml] [options]

After the clutter-clearing demo of lecture 5 (Bin Picking) of MIT's Robotic
Manipulation course: random YCB objects lie in bin A; a KUKA iiwa with a
Schunk WSG gripper moves them one by one into bin B, and when bin A is empty
it moves them all back, forever.  Six depth cameras look into the bins and a
GraspSelector proposes antipodal grasps from the point clouds.

All decisions are made by ``bin_picking.scxml`` (open it with
``python orchestration_editor.py``); this script only builds the cell
(examples/common/bin_picking.py) and wires the machine's ports to it.

Open the Meshcat URL that is printed and use the buttons on the right:

* Start / Stop       toggles the ``start`` input (Stop takes effect at the
                     next Settle, i.e. after the current object is dropped)
* Stop simulation    ends the script (or press Ctrl+C)

With ``--debug`` the simulation publishes all port values through DrakeMap's
drake_probe; open this machine in the editor and press Ctrl+L (Live) to see
the active state follow the simulation.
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
from drake_scxml import ScxmlStateMachine  # noqa: E402
from sim_tools import MeshcatToggles, StatusPrinter, add_common_arguments, run  # noqa: E402


def build_simulation(path, meshcat=None, period=0.01, start=False, objects=6, seed=None):
    """Returns (simulator, cell, state machine)."""
    builder = DiagramBuilder()
    cell = build_bin_picking_cell(builder, meshcat, num_objects=objects, seed=seed)
    fsm = builder.AddSystem(ScxmlStateMachine(path, period=period))
    connect_orchestrator(builder, cell, fsm)
    buttons = builder.AddNamedSystem(
        "buttons", MeshcatToggles(meshcat, {"start": "Start / Stop"}, {"start": start})
    )
    builder.Connect(buttons.GetOutputPort("start"), fsm.GetInputPort("start"))
    status = builder.AddNamedSystem(
        "status",
        StatusPrinter(
            meshcat,
            "state",
            {
                "Idle": Rgba(1, 0.85, 0.2, 1),
                "BinsEmpty": Rgba(1, 0.85, 0.2, 1),
                "*": Rgba(0.3, 0.85, 0.3, 1),
            },
        ),
    )
    builder.Connect(fsm.GetOutputPort("active_state"), status.get_input_port())
    diagram = builder.Build()
    simulator = Simulator(diagram)
    cell.initialize(simulator.get_mutable_context(), seed)
    return simulator, cell, fsm


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("scxml", nargs="?", default=HERE / "bin_picking.scxml")
    add_common_arguments(ap)
    args = ap.parse_args()

    meshcat = None if args.headless else StartMeshcat()
    simulator, cell, fsm = build_simulation(
        args.scxml, meshcat, args.period, args.start or args.headless, args.objects, args.seed
    )
    simulator.set_target_realtime_rate(0 if args.headless else args.rate)
    print(f"State machine '{fsm.get_name()}': {', '.join(fsm.state_names)}")
    simulator.Initialize()
    if meshcat is not None:
        print(f"Open {meshcat.web_url()} and press 'Start / Stop'.")
    ctx = fsm.GetMyContextFromRoot(simulator.get_context())

    def put_back(root_context):  # a helping hand for objects that fell out of the bins
        into = "A" if fsm.get_value(ctx, "from_a") else "B"
        if n := cell.respawn_escaped(root_context, into):
            print(f"  ** {n} object(s) fell out; put back into bin {into}")

    run(
        simulator, meshcat, args, "bin_picking_fsm", HERE,
        skip=cell.heavy_systems, on_step=put_back,
    )

    print(
        f"Moved {fsm.get_value(ctx, 'picked')} object(s), "
        f"{fsm.get_value(ctx, 'misses')} miss(es); state: {fsm.get_active_state(ctx)}"
    )


if __name__ == "__main__":
    main()
