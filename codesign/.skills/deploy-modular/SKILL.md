---
name: deploy-modular
description: Design shared modular robot hardware, and deploy by choosing the mount, and write task controllers using the exported benchmark inputs and host simulator client in a coding experiment.
---

# Modular robot deployment in the coding sandbox

Read `/work/AGENTS.md` for the selected suite, task list, workspace inputs,
required `eef_tool`, and budgets. Read every selected task YAML, layout, style,
`/opt/codesign/physics_defaults.json`, the required tool profile under
`/opt/codesign/tool_profiles/`, and robot/mount schemas under
`/opt/codesign/sdk/byorobotsim/schemas/`. Asset references are relative to their
input documents; the exported input tree preserves those paths.

Deliver shared hardware(s) and reset configuration for all selected tasks:

- `/work/design/mount.yaml`.
- Contiguous `/work/design/robot_1.yaml` through `robot_n.yaml`. You are allowed to create multiple robots if needed for tasks not reachable by one robot, create their id as robot_1, ..., robot_n
- In `mount.yaml`, use hardware key `robot` for one submitted file; with multiple files, use each submitted filename stem (`robot_1`, `robot_2`, ...).
- `/work/design/controllers/<task_id>.py` for every selected task.

Optimize the delivered hardware and controllers to maximize task performance across all selected tasks.

Use modular robot schema 6.0 and mount schema 1.0. All tool modules must use the
required profile; multiple robot/tool instances may share it. Preserve tool
geometry and physics. Check mount clearance, reachability, collisions, joint
limits, and load capacity using the exported geometry and planner APIs. Validate
YAML with `byorobotsim.sim.core.document_validation.load_validated_document` and
the explicit schema names `robot.embodiment.schema.yaml` and
`robot.mount.schema.yaml`. Omit optional `$schema` fields that would refer to
host-only paths.

Modular bases follow the selected workspace mount's orientation. Do not set
`mount_yaw`; that field is reserved for non-modular imported robots.

Connect opposing module faces, such as `+x` to `-x`; the mounted tool face must
match its connection. Schema validation alone does not establish physical
assembly validity. Check the candidate with a real simulator reset.

Each task controller defines one concrete `MotionController` subclass, sets
`TASK_ID` and `planning_backend = "mujoco"`, and constructs a `MujocoPlanner`.
Call `super().__init__(context, MujocoPlanner(context))` and implement a lazy
`program()` with the inherited motion commands. Inherit `control(obs)`. Keep
task-specific code in that task's file and use observations for moving scene
state. Construct controllers from the simulator's supplied context; environment
handles and task implementation modules are unavailable. The local planner
operates on an independent model. Use the episode seed from the supplied context
for explicit random generators.

Before control, call `planner.configure(arm_joint_ids, tool_body_id)`. Joint IDs
come from the action metadata; tool body IDs must match keys in
`context['planning']['zero_link_positions']`. The planner adds the `robot/`
prefix internally. YAML frame aliases may differ from compiled body names.

Use `from simulator import Simulator`. `reset(task_id, design="/work/design")`
sends only hardware and mount YAML to the host and returns the initial
observation. Construct the local controller with `sim.context`, which contains
action specifications, `episode_seed`, and geometry for its independent planner.
The host never imports your controller. Each accepted reset consumes one trial,
including invalid candidates or task selections; seeds cycle through the
configured list across all tasks and connections. Resetting an active episode
finalizes it and exposes its partial result as `sim.previous_result`.

`step(action)` advances 0.02 simulated seconds and returns `observation`,
`diagnostics`, and `done`. Stop stepping when `done` is true. Only terminal
replies contain `result`: cumulative `reward`, `success`, `failure`, final
evaluator `metrics`, and `stop_reason`, along with timing and effort accounting.
Reset can also immediately finish an episode; check `sim.done` and
`sim.last_result`. `render()` returns RGB pixels from the main authored camera;
`render(camera_id)` selects another authored camera without advancing physics.
`close()` returns the cached terminal result, or finalizes an unfinished episode
with `completed: false` and its measured partial results. Repeated close calls
return the same result. Unavailable measurements are `None`.

For example, after implementing `DoorController` in the indicated task file:

```python
from simulator import Simulator
from design.controllers.open_door import DoorController

with Simulator() as sim:
    obs = sim.reset("open_door")
    controller = DoorController(sim.context)
    while not sim.done:
        reply = sim.step(controller.control(obs))
        obs = reply["observation"]
    print(sim.close())
```

Run the controller in the sandbox. Use measured terminal feedback to revise the
shared hardware, mount, and task controllers. Recheck affected tasks after shared
hardware changes and respect the suite-wide trial budget.

Keep scratch files under `/work/`. Final controllers must work with the supplied
context and observations without relying on scratch files or `/work` YAML paths.
Leave the best candidate under `/work/design/` before the session ends. Final
scoring uses separate seeds after the host freezes the submission. The host
records actual rollouts and measurements; report unavailable results explicitly
and never invent scores or videos.
