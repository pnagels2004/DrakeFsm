#!/usr/bin/env python3
"""
Example: run an SCXML state machine (made with scxml_editor.py) in a Drake
simulation.

    python example_drake_sim.py [machine.scxml] [--duration 3.0]

All ports of the state machine system are generated from the SCXML file.
This script drives the ``start`` input (if the machine has one) with a
False -> True step at t = 1 s, leaves the other inputs unconnected (they read as
their defaults), logs every vector output and prints the state timeline.
"""

import argparse
from pathlib import Path
import pydot

from pydrake.systems.analysis import Simulator
from pydrake.common.value import Value
from pydrake.systems.framework import DiagramBuilder, LeafSystem
from pydrake.systems.primitives import LogVectorOutput

from drake_scxml import ScxmlStateMachine

HERE = Path(__file__).resolve().parent


class StepButton(LeafSystem):
    """Abstract Value[bool] output that becomes True at t >= t_step."""

    def __init__(self, t_step):
        super().__init__()
        self.DeclareAbstractOutputPort(
            "pressed",
            lambda: Value[bool](False),
            lambda ctx, out: out.set_value(ctx.get_time() >= t_step),
        )


def main():
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    ap.add_argument("scxml", nargs="?", default=HERE / "example_state_machine.scxml")
    ap.add_argument("--duration", type=float, default=3.0)
    ap.add_argument(
        "--period", type=float, default=1e-3, help="state machine step period [s]"
    )
    args = ap.parse_args()

    builder = DiagramBuilder()
    fsm = builder.AddSystem(ScxmlStateMachine(args.scxml, period=args.period))

    print(f"State machine '{fsm.get_name()}'")
    for i in range(fsm.num_input_ports()):
        print(f"  input  : {fsm.get_input_port(i).get_name()}")
    for i in range(fsm.num_output_ports()):
        print(f"  output : {fsm.get_output_port(i).get_name()}")

    # Drive the bool `start` input (a Value[bool] port) with a step at t = 1 s.
    if fsm.HasInputPort("start"):
        src = builder.AddSystem(StepButton(1.0))
        src.set_name("start_button")
        builder.Connect(src.get_output_port(), fsm.GetInputPort("start"))

    # Log every vector-valued output (incl. active_state_index).
    loggers = {}
    for i in range(fsm.num_output_ports()):
        port = fsm.get_output_port(i)
        if port.get_data_type().name == "kVectorValued":
            loggers[port.get_name()] = LogVectorOutput(
                port, builder, publish_period=args.period
            )

    diagram = builder.Build()
    graph = pydot.graph_from_dot_data(diagram.GetGraphvizString(max_depth=10))[0]

    graph.write_svg("system_diagram.svg")
    simulator = Simulator(diagram)
    simulator.AdvanceTo(args.duration)

    context = simulator.get_context()
    fsm_ctx = fsm.GetMyContextFromRoot(context)

    # State timeline from the logged index.
    log = loggers["active_state_index"].FindLog(context)
    idx = log.data()[0].astype(int)
    changes = [0] + [k for k in range(1, len(idx)) if idx[k] != idx[k - 1]]
    print("\nState timeline:")
    for k in changes:
        print(f"  t = {log.sample_times()[k]:7.3f} s  ->  {fsm.state_names[idx[k]]}")

    print(
        f"\nFinal state at t = {context.get_time():.3f} s: {fsm.get_active_state(fsm_ctx)}"
    )
    for sig in fsm.model.of_kind("output"):
        print(f"  {sig.name:20s} = {fsm.GetOutputPort(sig.name).Eval(fsm_ctx)}")


if __name__ == "__main__":
    main()
