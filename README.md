# DrakeFsm

Draw a state machine in a graphical editor, save it as SCXML, and run it as a
[Drake](https://drake.mit.edu/) `LeafSystem` in a simulation.

> [!WARNING]
> **Disclaimer:** This project is vibe coded: it was built mostly with an AI
> coding assistant, and its code has not been carefully reviewed. It is
> offered **as is, with no support or guarantees**. Issues and pull requests
> may go unanswered. Use at your own risk.
>
> It has **only been tested on Fedora Linux**. Other distributions, macOS and
> Windows may or may not work.

## What's in here

| File | Purpose |
| --- | --- |
| `scxml_editor.py` | PySide6 GUI for drawing state machines and saving them as SCXML |
| `drake_scxml.py` | `ScxmlStateMachine`, a Drake `LeafSystem` that loads and runs an SCXML file |
| `example_drake_sim.py` | Example simulation that wires the state machine into a Drake diagram |
| `example_state_machine.scxml` | Small example machine (`IDLE` → `Starting` once `start` becomes true) |
| `system_diagram.svg` | Diagram of the example system, written by `example_drake_sim.py` |

## Requirements

- Python 3.10+
- [`drake`](https://drake.mit.edu/installation.html) (pydrake) and `numpy` for the runtime
- `PySide6` for the editor
- `pydot` for the example (it writes the system diagram)

```bash
pip install drake numpy PySide6 pydot
```

## How it works

```
 scxml_editor.py  ──save──▶  machine.scxml  ──load──▶  ScxmlStateMachine (Drake LeafSystem)
```

### 1. Design the machine in the editor

```bash
python scxml_editor.py [machine.scxml]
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

## Example

```bash
python example_drake_sim.py [machine.scxml] [--duration 3.0] [--period 1e-3]
```

The example loads `example_state_machine.scxml` by default. It drives the
`start` input with a False → True step at t = 1 s, logs every vector output,
writes `system_diagram.svg`, and prints the state timeline and final output
values.
