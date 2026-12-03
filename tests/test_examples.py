"""Runs both bin-picking examples headless (no Meshcat) for a while and checks
that the orchestrators actually move objects between the bins.

    python -m unittest tests.test_examples      # ~1-2 min
"""

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
EX = ROOT / "examples"
sys.path[:0] = [str(ROOT), str(EX / "common"), str(EX / "state_machine"), str(EX / "behavior_tree")]

import run_behavior_tree  # noqa: E402
import run_state_machine  # noqa: E402

CASES = {
    "state machine": (run_state_machine, EX / "state_machine" / "bin_picking.scxml"),
    "behaviour tree": (run_behavior_tree, EX / "behavior_tree" / "bin_picking.bt.xml"),
}


class TestExamples(unittest.TestCase):
    def test_moves_objects(self):
        for name, (run, path) in CASES.items():
            with self.subTest(name):
                sim, cell, orch = run.build_simulation(path, None, start=True, seed=1)
                sim.Initialize()
                sim.AdvanceTo(60.0)
                ctx = orch.GetMyContextFromRoot(sim.get_context())
                self.assertGreaterEqual(orch.get_value(ctx, "picked"), 2)

if __name__ == "__main__":
    unittest.main()
