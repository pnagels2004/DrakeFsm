"""Tick-engine tests for drake_bt (no simulation needed).

    python -m unittest discover tests      # or: pytest tests
"""

import sys
import tempfile
import textwrap
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from drake_bt import (  # noqa: E402
    FAILURE,
    IDLE,
    RUNNING,
    SUCCESS,
    BtModel,
    BtRunner,
    fresh_memory,
)

HEADER = """<?xml version='1.0' encoding='utf-8'?>
<root xmlns:dk="urn:drake-scxml-editor:1" BTCPP_format="4">
  <dk:datamodel>
    <dk:data id="a" dk:kind="input" dk:type="bool" dk:default="false"/>
    <dk:data id="b" dk:kind="input" dk:type="bool" dk:default="false"/>
    <dk:data id="x" dk:kind="output" dk:type="float" dk:default="0.0"/>
    <dk:data id="n" dk:kind="variable" dk:type="int" dk:default="0"/>
  </dk:datamodel>
  <BehaviorTree ID="T">
"""
FOOTER = "  </BehaviorTree>\n</root>\n"


class Harness:
    def __init__(self, body):
        with tempfile.NamedTemporaryFile("w", suffix=".bt.xml", delete=False) as f:
            f.write(HEADER + textwrap.dedent(body) + FOOTER)
        self.model = BtModel(f.name)
        Path(f.name).unlink()
        self.runner = BtRunner(self.model)
        self.mem = fresh_memory(self.model)
        self.values = {
            s.name: s.default for s in self.model.signals.values() if s.kind != "input"
        }
        self.inputs = {"a": False, "b": False}
        self.t = 0.0
        self.last = None

    def tick(self, dt=0.1, **inputs):
        self.inputs.update(inputs)
        ns = dict(self.values, **self.inputs, t=self.t, context_time=self.t)
        st, self.mem, self.values, self.last = self.runner.tick(
            ns, self.t, self.mem, self.values
        )
        if st in (SUCCESS, FAILURE):
            self.mem = fresh_memory(self.model)
        self.t += dt
        return st

    def status(self, name):
        n = next(n for n in self.model.nodes if n.name == name)
        return self.last[n.index]


def action(name, success="", failure="", timeout="", x=None, inc=False):
    attrs = f'name="{name}"'
    for k, v in (("success", success), ("failure", failure), ("timeout", timeout)):
        if v:
            attrs += f' dk:{k}="{v}"'
    body = ""
    if x is not None:
        body += f'<dk:assign location="x" expr="{x}" dk:mode="expr"/>'
    if inc:
        body += '<dk:assign location="n" expr="n + 1" dk:mode="expr"/>'
    return f'<Action ID="Assign" {attrs}>{body}</Action>'


def cond(name, expr):
    return f'<Condition ID="Expr" name="{name}" dk:cond="{expr}"/>'


class TestLeaves(unittest.TestCase):
    def test_condition(self):
        h = Harness(cond("C", "a"))
        self.assertEqual(h.tick(), FAILURE)
        self.assertEqual(h.tick(a=True), SUCCESS)

    def test_action_instant_and_assigns_in_order(self):
        h = Harness(
            '<Action ID="Assign" name="A">'
            '<dk:assign location="n" expr="5" dk:mode="expr"/>'
            '<dk:assign location="x" expr="n * 2.0" dk:mode="expr"/></Action>'
        )
        self.assertEqual(h.tick(), SUCCESS)
        self.assertEqual(h.values["x"], 10.0)

    def test_action_runs_until_success(self):
        h = Harness(action("A", success="time_in_node &gt;= 0.25", inc=True))
        self.assertEqual(h.tick(), RUNNING)  # t=0.0
        self.assertEqual(h.tick(), RUNNING)  # t=0.1
        self.assertEqual(h.tick(), RUNNING)  # t=0.2
        self.assertEqual(h.tick(), SUCCESS)  # t=0.3
        self.assertEqual(h.values["n"], 1)  # assigns ran once
        self.assertEqual(h.tick(), RUNNING)  # restarted
        self.assertEqual(h.values["n"], 2)

    def test_action_failure_and_timeout(self):
        h = Harness(action("A", success="False", failure="b"))
        self.assertEqual(h.tick(), RUNNING)
        self.assertEqual(h.tick(b=True), FAILURE)
        h = Harness(action("A", success="False", timeout="0.25"))
        self.assertEqual([h.tick() for _ in range(4)], [RUNNING] * 3 + [FAILURE])


class TestControl(unittest.TestCase):
    def test_sequence_has_memory(self):
        h = Harness(
            f'<Sequence name="S">{cond("C", "a")}'
            f'{action("A", success="b", inc=True)}</Sequence>'
        )
        self.assertEqual(h.tick(a=True), RUNNING)
        # condition no longer true, but a memory sequence does not re-check it
        self.assertEqual(h.tick(a=False), RUNNING)
        self.assertEqual(h.status("C"), IDLE)
        self.assertEqual(h.tick(b=True), SUCCESS)
        self.assertEqual(h.values["n"], 1)

    def test_reactive_sequence_halts_running_child(self):
        h = Harness(
            f'<ReactiveSequence name="S">{cond("C", "a")}'
            f'{action("A", success="False", inc=True)}</ReactiveSequence>'
        )
        self.assertEqual(h.tick(a=True), RUNNING)
        self.assertEqual(h.tick(), RUNNING)
        self.assertEqual(h.values["n"], 1)
        self.assertEqual(h.tick(a=False), FAILURE)
        self.assertEqual(h.status("A"), IDLE)
        self.assertEqual(h.tick(a=True), RUNNING)
        self.assertEqual(h.values["n"], 2)  # halted, so it started again

    def test_fallback(self):
        h = Harness(
            f'<Fallback name="F">{cond("C", "a")}{action("A", x="1.0")}</Fallback>'
        )
        self.assertEqual(h.tick(a=True), SUCCESS)
        self.assertEqual(h.values["x"], 0.0)
        self.assertEqual(h.tick(a=False), SUCCESS)
        self.assertEqual(h.values["x"], 1.0)

    def test_reactive_fallback_preempts(self):
        h = Harness(
            f'<ReactiveFallback name="F">{cond("C", "a")}'
            f'{action("A", success="False")}</ReactiveFallback>'
        )
        self.assertEqual(h.tick(), RUNNING)
        self.assertEqual(h.tick(a=True), SUCCESS)
        self.assertEqual(h.status("A"), IDLE)

    def test_parallel_thresholds(self):
        body = (
            '<Parallel name="P" success_count="{s}" failure_count="{f}">'
            + action("A", success="time_in_node &gt;= 0.15")
            + action("B", success="a", failure="b")
            + "</Parallel>"
        )
        h = Harness(body.format(s=-1, f=1))
        self.assertEqual(h.tick(), RUNNING)
        self.assertEqual(h.tick(), RUNNING)
        self.assertEqual(h.tick(), RUNNING)  # t=0.2: A done, B still running
        self.assertEqual(h.status("A"), SUCCESS)
        self.assertEqual(h.tick(), RUNNING)
        self.assertEqual(h.status("A"), IDLE)  # finished children are not re-ticked
        self.assertEqual(h.tick(a=True), SUCCESS)
        h = Harness(body.format(s=1, f=2))
        self.assertEqual(h.tick(), RUNNING)
        self.assertEqual(h.tick(b=True), RUNNING)  # B failed, 1 failure < 2
        self.assertEqual(h.tick(b=False), SUCCESS)  # A reached its success


class TestDecorators(unittest.TestCase):
    def test_inverter_force(self):
        self.assertEqual(Harness(f"<Inverter>{cond('C', 'a')}</Inverter>").tick(), SUCCESS)
        self.assertEqual(
            Harness(f"<ForceSuccess>{cond('C', 'a')}</ForceSuccess>").tick(), SUCCESS
        )
        self.assertEqual(
            Harness(f"<ForceFailure>{cond('C', 'True')}</ForceFailure>").tick(), FAILURE
        )

    def test_repeat(self):
        h = Harness(f'<Repeat num_cycles="3">{action("A", inc=True)}</Repeat>')
        self.assertEqual([h.tick() for _ in range(3)], [RUNNING, RUNNING, SUCCESS])
        self.assertEqual(h.values["n"], 3)

    def test_retry(self):
        h = Harness(
            f'<RetryUntilSuccessful num_attempts="3">'
            f'{action("A", failure="True", inc=True)}</RetryUntilSuccessful>'
        )
        self.assertEqual([h.tick() for _ in range(3)], [RUNNING, RUNNING, FAILURE])
        self.assertEqual(h.values["n"], 3)
        h = Harness(
            f'<RetryUntilSuccessful num_attempts="3">{cond("C", "n &gt; 0")}'
            f"</RetryUntilSuccessful>"
        )
        self.assertEqual(h.tick(), RUNNING)

    def test_timeout(self):
        h = Harness(f'<Timeout msec="250">{action("A", success="False")}</Timeout>')
        self.assertEqual([h.tick() for _ in range(4)], [RUNNING] * 3 + [FAILURE])
        self.assertEqual(h.status("A"), IDLE)


class TestParsing(unittest.TestCase):
    def test_errors(self):
        for body, msg in (
            ("<Inverter/>", "exactly one child"),
            ("<Sequence/>", "at least one child"),
            (f"<Bogus>{cond('C', 'a')}</Bogus>", "exactly one root"),
            (
                '<Action ID="Assign" name="A">'
                '<dk:assign location="a" expr="1" dk:mode="expr"/></Action>',
                "cannot assign input",
            ),
        ):
            with self.subTest(body=body), self.assertRaisesRegex(ValueError, msg):
                Harness(body)

    def test_example_file(self):
        m = BtModel(HERE.parent / "examples" / "behavior_tree" / "bin_picking.bt.xml")
        self.assertEqual(m.root.name, "Root")
        self.assertEqual(
            [c.name for c in m.root.children], ["EmergencyStop", "Stopped", "PickAndPlace"]
        )

if __name__ == "__main__":
    unittest.main()
