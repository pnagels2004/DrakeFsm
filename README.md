# DrakeFsm

Draw a state machine or a behaviour tree in a graphical editor, save it, and
run it as a [Drake](https://drake.mit.edu/) `LeafSystem` in a simulation.

> [!WARNING]
> **Disclaimer:** This project is vibe coded: it was built mostly with an AI
> coding assistant, and its code has not been carefully reviewed. It is
> offered **as is, with no support or guarantees**. Issues and pull requests
> may go unanswered. Use at your own risk.
>
> It has **only been tested on Fedora Linux**. Other distributions, macOS and
> Windows may or may not work.

> [!NOTE]
> This is an independent project. It is **not affiliated with, endorsed by,
> or supported by** MIT, the Drake project, the Robot Locomotion Group, or
> Toyota Research Institute (or Toyota). "Drake" is used here only to say
> which simulator this code works with.

## What's in here

| File | Purpose |
| --- | --- |
| `orchestration_editor.py` | PySide6 GUI for drawing state machines (SCXML) and behaviour trees (`.bt.xml`) |
| `drake_scxml.py` | `ScxmlStateMachine`, a Drake `LeafSystem` that loads and runs an SCXML file |
| `drake_bt.py` | `BehaviorTreeSystem`, a Drake `LeafSystem` that loads and runs a behaviour tree |
| `examples/state_machine/` | Bin picking orchestrated by a state machine (`bin_picking.scxml`) |
| `examples/behavior_tree/` | The same bin picking orchestrated by a behaviour tree (`bin_picking.bt.xml`) |
| `examples/common/` | The bin-picking cell (`bin_picking.py`) and run helpers (`sim_tools.py`) |
| `tests/` | Tests for the behaviour tree tick engine, plus headless runs of both examples |

## Requirements

- Python 3.10+
- [`drake`](https://drake.mit.edu/installation.html) (pydrake) and `numpy` for the runtime
- `PySide6` for the editor
- `pydot` only for the examples' `--diagram` option

```bash
pip install drake numpy PySide6 pydot
```

## How it works

```
 orchestration_editor.py  ──save──▶  machine.scxml  ──load──▶  ScxmlStateMachine (Drake LeafSystem)
```

### 1. Design the machine in the editor

```bash
python orchestration_editor.py [machine.scxml]
```

- **Signals panel (left):** define the machine's **Inputs**, **Outputs** and
  **Variables**, each with a name, type, size and default value.
- **Canvas (centre):** press `A` or right-click to add a state. Double-click a
  state to rename it. Drag from the purple dot on a state's header (or
  Shift+drag the state) onto another state to make a transition, and
  double-click a transition to edit its condition. Use the mouse wheel to zoom,
  right-drag to pan, and `Del` to delete the selection.
- **Inspector (right):** set what each state assigns to its outputs and
  variables on entry.
- **Live view (`Ctrl+L`, or `--live [values.json]`):** follow a running
  simulation through the snapshots that DrakeMap's `drake_probe.run_debug()`
  writes to `~/.cache/drake_diagram_viewer/*.values.json`. The active state is
  highlighted, the last transition taken is shown in orange, and live
  input/output values appear in the Live panel.

**Web view (`--web`):** `python orchestration_editor.py [FILE] --web [--port 8765]`
opens the editor as usual. It also serves a read-only mirror of whatever is
open in it on port 8765 (`http://localhost:8765`, or this machine's address
from another device, e.g. its Tailscale IP). The page:

- follows the file you open or switch to, unsaved edits included
- has its own **Live** toggle, independent of the editor's, which follows the
  newest drake_probe snapshot
- has a **Panel** button to hide the side panel with the state,
  inputs/outputs and history
- can be zoomed and panned (double-click or **Fit** to fit)
- has a **Follow** button that keeps the active state (or the running nodes)
  centred and zoomed in; panning or zooming by hand turns it off

Other shortcuts: `Ctrl+K` checks the machine for errors, `F` fits the view,
`F2` renames, `Ctrl+1/2/3` toggle the side panels and `Ctrl+H` hides or
restores all panels.

### 2. The file format

Files are standard SCXML plus a small `dk:` extension namespace
(`urn:drake-scxml-editor:1`) that stores signal types, defaults and layout, so
files round-trip without losing anything:

```xml
<data id="start" expr="False" dk:kind="input" dk:type="bool" dk:default="false"/>
<state id="IDLE" dk:x="-350" dk:y="-90">
  <transition target="Starting" cond="start"/>
</state>
```

Every `expr` / `cond` is a Python expression, so the runtime can evaluate it
directly.

### 3. Run it in Drake

```python
from pydrake.systems.framework import DiagramBuilder
from drake_scxml import ScxmlStateMachine

builder = DiagramBuilder()
fsm = builder.AddSystem(ScxmlStateMachine("machine.scxml", period=1e-3))
```

All ports are generated from the file:

- every **input** signal becomes an input port
- every **output** signal becomes an output port
- every **variable** lives in the system's abstract state
- two extra outputs report the active state: `active_state` (string) and
  `active_state_index` (vector of size 1, the state's index in document order)
- if any transition uses `event="..."`, an extra abstract input port `events`
  is added (an iterable of the event names active during the step)

Input ports that aren't connected read as the signal's default value.

**Port types**

| Signal type | Drake port |
| --- | --- |
| `bool` | abstract, `Value[bool]` |
| `int`, `float` | vector of size 1 |
| `vector`, `list[bool]`, `list[int]` | vector of `dk:size` (for `list[bool]`, > 0.5 means `True`) |
| `string` | abstract, `Value[str]` |
| `RigidTransform` / `RotationMatrix` | abstract, `Value[RigidTransform]` / `Value[RotationMatrix]` |
| `custom` | abstract, `Value[object]` |

Pass `abstract_ports=True` (all signals) or `abstract_ports={"name", ...}` to
use abstract ports for vector-typed signals as well.

**Semantics**

- The machine steps on a periodic unrestricted update every `period` seconds.
- On each step, the active state's transitions are checked in document order.
  The first one whose `cond` is true (an empty `cond` counts as true) and whose
  event, if it has one, is present fires. Its `<assign>` actions run, then the
  target state's `<onentry>` assigns run.
- At most one transition fires per step.
- Outputs are latched: they keep the last assigned value and depend only on
  state, so they have no direct feedthrough from the inputs.

Expressions can use the signal names, `t` / `context_time`
(`context.get_time()`), `time_in_state`, `np`, `math`, `RigidTransform`,
`RotationMatrix`, `RollPitchYaw` and a small set of builtins (`abs`, `min`,
`max`, `all`, `any`, `len`, `round`, `sum`, `bool`, `int`, `float`).

## Behaviour trees

The same editor also draws behaviour trees. Use **File ▸ New behaviour tree**
(`Ctrl+Shift+N`), start it with `python orchestration_editor.py --bt`, or open a
`.bt.xml` file. The editor picks the mode from the file. The Signals panel
works the same as for state machines.

### Editing

- **Add a node:** press `A`, use **＋ Node**, or right-click the canvas. If one
  node is selected, `A` adds the new node as its child.
- **Connect nodes:** drag from the purple dot at the bottom of a node (or
  Shift+drag the node) onto another node. That node becomes its child.
  Right-click a node to **Add child**, **Set as root** or **Detach from parent**.
- **Child order:** children run left to right. The numbers on the links show
  the order, and moving a child sideways changes it.
- **Layout:** `L` arranges the tree top-down.
- **Inspector:** set the node's name and parameters. For a Condition, set its
  expression. For an Action, set its outputs and variables, its
  success/failure expressions and its timeout.
- **Live view (`Ctrl+L`):** works as it does for state machines. Running nodes
  glow yellow, nodes that succeeded on the last tick are green, failed nodes
  are red, and nodes that weren't ticked are dimmed. The history lists changes
  in the set of running leaves.

### File format

The structure follows [BehaviorTree.CPP](https://www.behaviortree.dev/) v4
(Groot2) XML, plus the same `dk:` namespace for signals, expressions and
layout:

```xml
<root BTCPP_format="4" main_tree_to_execute="Main" dk:on_finish="restart"
      xmlns:dk="urn:drake-scxml-editor:1">
  <dk:datamodel>
    <dk:data id="start" expr="False" dk:kind="input" dk:type="bool" dk:default="false"/>
  </dk:datamodel>
  <BehaviorTree ID="Main">
    <ReactiveSequence name="root" dk:x="0" dk:y="0">
      <Condition ID="Expr" name="StartPressed" dk:cond="start"/>
      <Action ID="Assign" name="SpinUp" dk:success="time_in_node &gt;= 0.5" dk:timeout="5.0">
        <dk:assign location="motor_speed" expr="0.5" dk:mode="const" dk:value="0.5"/>
      </Action>
    </ReactiveSequence>
  </BehaviorTree>
</root>
```

`<dk:data>` and `<dk:assign>` use the same attributes as SCXML's `<data>` and
`<assign>`. Nodes that aren't connected to the root are kept in a
`<dk:detached>` element. The runtime ignores them.

### Nodes

| Category | Node | Parameters / fields |
| --- | --- | --- |
| Control | `Sequence`, `Fallback` | remember the running child and resume there |
| | `ReactiveSequence`, `ReactiveFallback` | restart from the first child every tick and halt a running child that is no longer reached |
| | `Parallel` | `success_count` (-1 = all), `failure_count` |
| Decorator | `Inverter`, `ForceSuccess`, `ForceFailure` | |
| | `Repeat` | `num_cycles` (-1 = forever) |
| | `RetryUntilSuccessful` | `num_attempts` (-1 = forever) |
| | `Timeout` | `msec` |
| Leaf | `Condition` | `cond`: SUCCESS if true or empty, FAILURE otherwise |
| | `Action` | assignments; `success`, `failure`, `timeout` [s] |
| | `AlwaysSuccess`, `AlwaysFailure` | |

**Action:** when an Action is ticked while it isn't RUNNING, it starts. Its
assignments run (outputs and variables), and `time_in_node` restarts at 0. On
that tick and every tick after it, the Action returns:

- FAILURE if `failure` is true or `timeout` has passed
- SUCCESS if `success` is true or empty
- RUNNING otherwise

### Run it in Drake

```python
from drake_bt import BehaviorTreeSystem
bt = builder.AddSystem(BehaviorTreeSystem("tree.bt.xml", period=1e-3))

# or let the file decide:
from drake_scxml import load_system
system = builder.AddSystem(load_system("tree.bt.xml", period=1e-3))
```

Ports are generated from the signals exactly as for `ScxmlStateMachine`, with
the same `abstract_ports` option. Extra outputs:

| Port | Contents |
| --- | --- |
| `tree_status` | vector(1): the root's status on the last tick |
| `node_status` | vector(N): each node's status on the last tick, in document order (0 = not ticked) |
| `node_status_packed` | the same, packed 2 bits per node (24 per float), so tools that truncate long vectors (drake_probe) still see all nodes |
| `running_leaves` | abstract `str`: comma-separated names of the RUNNING leaves |

Status codes: 0 IDLE, 1 RUNNING, 2 SUCCESS, 3 FAILURE.

**Semantics**

- The root is ticked once per `period`, on a periodic unrestricted update.
- `Repeat` and `RetryUntilSuccessful` tick their child at most once per tick.
- When the root returns SUCCESS or FAILURE, the tree is reset. By default
  (`dk:on_finish="restart"`), it is ticked again from scratch on the next
  step. With `dk:on_finish="hold"` it stops ticking, and the outputs keep
  their values. Toggle this with **Edit ▸ Restart tree when it finishes**.
- Outputs are latched, as for the state machine.
- Expressions can use the signal names, `t`, `context_time` and
  `time_in_node`, plus the same helpers as the state machine.
- A ReactiveSequence re-ticks every child before the running one on every
  tick. An Action that already succeeded there starts again. To run actions
  one after another under a reactive condition, put them in a plain
  `Sequence` (as `Carry` does in `examples/behavior_tree`).

## Examples

Both examples are a bin-picking cell modelled on the clutter-clearing demo from
lecture 5 (Bin Picking) of MIT's
[Robotic Manipulation](https://manipulation.csail.mit.edu/clutter.html) course,
rebuilt with plain pydrake (the course's `manipulation` package isn't needed).

- **The cell:** a KUKA iiwa with a Schunk WSG gripper stands between two bins.
  Random YCB objects are dropped into bin A. The robot moves them one by one
  into bin B, and when bin A is empty it moves them all back, forever.
- **Perception:** six depth cameras (three per bin) produce point clouds. A
  `GraspSelector` samples antipodal grasps from them, ported from the course's
  `GenerateAntipodalGraspCandidate` / `GraspCandidateCost`, and checks each
  with inverse kinematics.
- **Contact:** hydroelastic. The objects and the fingers are compliant, the
  bins and the floor rigid, so a grasp holds the object with contact patches
  and it doesn't spin in the gripper. After a grasp the arm lifts to 0.45 m,
  well above the bin walls, and carries the object at that height.
- **The orchestrator:** every decision (when to scan, which bin, approach,
  grasp, lift, carry, drop, what to do after a miss) is made by the state
  machine or behaviour tree file. You can open and edit it in
  `orchestration_editor.py`.

```
orchestrator ──X_target (RigidTransform)──▶ IK + joint-space move ──▶ iiwa joint PD
             ──gripper_cmd (float, m)────▶ WSG position controller
             ──scan_request (int)────────▶ GraspSelector (cameras → point clouds → grasps)
             ◀──X_WE, gripper_width, scan_done, grasp_A/cost_A, grasp_B/cost_B──
```

```
examples/
├── common/
│   ├── bin_picking.py           cell, cameras, grasp selection, arm controller
│   └── sim_tools.py             Meshcat buttons, status lamp, run loop / --debug
├── state_machine/
│   ├── bin_picking.scxml        10 states
│   └── run_state_machine.py
└── behavior_tree/
    ├── bin_picking.bt.xml       30 nodes
    └── run_behavior_tree.py
```

### Running

```bash
python examples/state_machine/run_state_machine.py
python examples/behavior_tree/run_behavior_tree.py
```

Each script prints a Meshcat URL. Open it, then press **Start / Stop** in the
Controls panel. The simulation runs in real time until you press
**Stop simulation** (or `Esc` in Meshcat, or Ctrl+C in the terminal).

In Meshcat:

- the orange marker is the commanded grasp pose (`X_target`)
- the dark boxes are the cameras
- after every scan, `point_clouds/cameras/*` shows what each camera saw (in
  colour). `point_clouds/grasp_input/*` (hidden at first; tick it in
  Meshcat's scene tree) is the cropped, merged cloud the grasps are sampled
  from, and `grasps/*` marks the chosen grasp in each bin (x red, y green,
  approach direction z blue)
- the lamp above the robot is green while working, yellow while idle or
  waiting, and red during an emergency stop

State changes (or running leaves) are printed in the terminal. Grasps can
miss and objects can slip; the orchestrator notices this and tries again.
Objects that fall out of the bins are put back by a "helping hand" so the demo
keeps going.

| Button | State machine | Behaviour tree |
| --- | --- | --- |
| **Start / Stop** | Stop takes effect at the next `Settle`, after the current object is dropped | Parks at once (`GoHome`) |
| **Emergency stop** | – | The arm freezes (`Freeze`); releasing it resumes |

### Live view with `--debug`

```bash
python examples/behavior_tree/run_behavior_tree.py --debug
python orchestration_editor.py examples/behavior_tree/bin_picking.bt.xml   # then Ctrl+L
```

`--debug` publishes the value of every port with
[DrakeMap](https://github.com/pnagels2004/DrakeMap)'s `drake_probe`, every
`--debug-period` simulated seconds (default 0.2), to
`~/.cache/drake_diagram_viewer/bin_picking_bt.values.json`
(`bin_picking_fsm` for the state machine). It also writes the system diagram
SVG next to the script.

- **In the editor:** the Live view (Ctrl+L) follows the running nodes or the
  active state.
- **In DrakeMap:** `python visualizer.py <that svg>` shows the port values in
  its inspector.

The cameras and the grasp selector are not probed, because that would render
images on every snapshot. `drake_probe.py` is looked up in `$DRAKEMAP_DIR`,
then in a `DrakeMap` checkout next to this repository.

If the full snapshots make the real-time rate dip, use `--lightdebug` instead:
it only publishes the state machine's `active_state` and `active_state_index`
(for the behaviour tree: `tree_status`, `running_leaves`, `node_status_packed`).
That is all the editor's Live view needs; DrakeMap's inspector then only shows
those ports.

### Options (both scripts)

| Option | Effect |
| --- | --- |
| `FILE` | another `.scxml` / `.bt.xml` with the same signals |
| `--start` | start without pressing Start |
| `--objects N` | number of YCB objects (default 6) |
| `--seed S` | random seed for the objects, their poses and the grasp sampling |
| `--duration T` | stop after T simulated seconds (default: run forever) |
| `--rate R` | target real-time rate (default 1.0) |
| `--period P` | orchestrator step / tick period (default 0.01 s) |
| `--headless` | no Meshcat; starts at once and runs as fast as possible |
| `--debug`, `--debug-period` | live values for the editor and DrakeMap (see above) |
| `--lightdebug` | like `--debug`, but only the orchestrator state (cheap) |

### Signals

Both orchestrators use the same signals (the tree also has `estop`):

| Kind | Signal | Type | Meaning |
| --- | --- | --- | --- |
| input | `start`, `estop` | bool | Meshcat toggles |
| input | `X_WE` | RigidTransform | measured grasp point, between the fingertips |
| input | `gripper_width` | float | measured finger opening [m] |
| input | `scan_done` | int | which `scan_request` the grasps below belong to |
| input | `grasp_A`, `grasp_B` | RigidTransform | best grasp found in each bin |
| input | `cost_A`, `cost_B` | float | their cost (`inf` = no grasp, the bin looks empty) |
| output | `X_target` | RigidTransform | commanded grasp point pose |
| output | `gripper_cmd` | float | commanded finger opening [m] (0.107 open, 0 closed) |
| output | `scan_request` | int | increase it to ask for new grasps |
| output | `picked` | int | objects moved so far |
| variable | `X_home`, `X_drop_A`, `X_drop_B` | RigidTransform | scan pose and drop poses |
| variable | `X_grasp`, `from_a` | | the grasp being executed, which bin is being emptied |

## Tests

```bash
python -m unittest discover tests      # or: pytest tests  (~1 min)
```

## License

DrakeFsm is released under the [BSD 3-Clause License](LICENSE), the same
license as Drake. Drake itself and the other dependencies keep their own
licenses.
