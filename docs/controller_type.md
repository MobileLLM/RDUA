# Controller type

`--controller-api` chooses whether the sandbox exports the benchmark's motion and planner APIs (`motion`, default) or only its bare observation/action controller interface (`base`). Both run Python locally at a 0.02-second control interval. The design model writes controller code; it is not called every tick.

The [input type](input_type.md) separately determines what observations and scene geometry that code receives. In particular, selecting `motion` with RGB-D inputs still requires a sensor `BaseController`, as explained below.

## Supplied APIs and responsibilities

| Setting | Supplied interface | What the task controller implements |
| --- | --- | --- |
| `--controller-api motion` with `ground_truth` | `MotionController`, motion commands, and the independent `MujocoPlanner` backend. | Planner configuration and a lazy task `program()` using motion commands. Inherit `control(obs)` unchanged. |
| `--controller-api motion` with `rgbd` | Full controller SDK, but no privileged scene/planning context. | A `BaseController.control(obs)` sensor policy with its own perception and control logic. |
| `--controller-api base` with either input type | Only `BaseController` and its physical-target-to-action conversion. | `control(obs)` plus task sequencing, kinematics, collision avoidance, planning, interpolation, feedback, and gripper timing. |

Base mode omits `MotionController`, planner backends, and motion-command modules from the exported SDK. Installed numerical libraries and raw MuJoCo primitives may be used for your own algorithms. Ground-truth scene geometry remains available in base mode; RGB-D keeps its sensor-only boundary.

## Motion controllers with ground truth

Each `controllers/<task_id>.py` defines exactly one concrete `MotionController` subclass. Set `TASK_ID` to the assigned task, set `planning_backend = "mujoco"`, construct your own `MujocoPlanner(context)`, and pass it to `super().__init__(context, planner)`. Implement `program()` and inherit `MotionController.control()` unchanged.

Before control, call `planner.configure(arm_joint_ids, tool_body_id)`. Select joint IDs from action metadata and the compiled tool body from `context["planning"]["zero_link_positions"]`. A YAML frame alias may differ from its compiled body ID; the planner adds the `robot/` prefix internally. The planner owns an independent local model, not a handle to host physics.

The task program yields commands such as `move_to`, `move_joints`, `hold`, `settle`, and `gripper`. The inherited controller executes those commands over successive observations and returns one action per tick. Read changing scene state from observations and seed explicit random generators with `context["episode_seed"]`.

The [hold controller](examples/hold_controller.py) is a minimal complete example for pipeline checks. It holds the reset pose rather than solving a task. Hardware-specific deployment instructions linked from [hardware policy](hardware_policy.md) explain joint/tool configuration.

## Bare controllers

With `--controller-api base`, each task file must define exactly one concrete class **directly** inheriting `BaseController`, implement its own `control(obs)`, and leave `planning_backend = None`. Set `TASK_ID` and call `super().__init__(context)` to retain episode metadata. For RGB-D also set `requires_privileged_obs = False`.

For example, this standalone controller holds the initial physical joint positions and keeps logical grippers open. Change `TASK_ID` for the task file where it is installed:

```python
from byorobotsim.controller import BaseController


class HoldController(BaseController):
    TASK_ID = "open_door"
    planning_backend = None
    requires_privileged_obs = False

    def __init__(self, context):
        super().__init__(context)
        self.targets = None

    def control(self, obs):
        actions = self.context["actions"]
        if self.targets is None:
            positions = dict(zip(self.context["joint_ids"], obs["joint_position"]))
            self.targets = {
                joint: float(positions[joint])
                for spec in actions.values()
                for joint in spec["joint_target_ranges"]
            }
        closures = {
            joint: 0.0
            for spec in actions.values()
            for joint in spec["ids"]
            if joint not in spec["joint_target_ranges"]
        }
        return self.joint_targets_to_action(self.targets, grippers=closures)
```

`joint_targets_to_action()` converts physical targets in radians/metres to normalized absolute-joint actions and clips targets to physical joint limits. It does not plan motion or add feedback. Logical gripper IDs are absent from `joint_target_ranges`; pass explicit closure fractions from 0 (open) to 1 (closed). Supply all physical targets and all gripper closures when using the helper.

With ground truth, a bare controller may use privileged state and `context["planning"]` as data for its own algorithms. Set `requires_privileged_obs = True` when the controller requires privileged observations. With RGB-D, infer scene state from images/depth and proprioception; no planning context is supplied.

## RGB-D with the motion SDK

Leaving `--controller-api motion` at its default does not make privileged planning data available to RGB-D controllers. Each RGB-D task file implements a concrete `BaseController` with `planning_backend = None` and `requires_privileged_obs = False`. Implement `control(obs)` directly; the bare hold example above satisfies this sensor contract too.

Choose `--controller-api base` when the experiment should additionally remove the supplied high-level motion/planner modules. The [input comparison](input_type.md) lists all four input/API combinations.

## Action contract, trials, and final execution

The context includes `task_id`, `control_timestep`, `episode_seed`, `joint_ids`, `joint_action_space`, `actions`, `cameras`, and `main_camera`. Each `context["actions"][robot_id]` specifies `ids`, `low`, `high`, `dtype`, and physical `joint_target_ranges`.

Return a mapping with exactly every declared robot instance ID. Each value must be a finite vector in declared action-ID order, with the correct shape, representable dtype, and values within bounds. Additional instances can scope joint/body IDs; read them from context instead of hard-coding prefixes.

During [trials](simulator.md#run-a-trial), instantiate the controller from `sim.context` after reset and call `sim.step(controller.control(obs))`. Python stays in the design sandbox; the host receives actions and never imports the controller there. Check `sim.done` immediately after reset and after each step.

During [final scoring](final-scoring.md), a fresh offline worker imports each task file, checks its selected interface, constructs it from context, and exchanges observations/actions over pipes. Import and initialization count toward the first `--controller-timeout` request. Subsequent requests have the same per-request limit. Invalid actions, imports, initialization, or timeouts are reported as controller failures.

Only expected hardware/mount YAML and the per-task Python files are frozen. Keep helpers and constants inside each task file; do not depend on scratch files, other controllers, external inference, or trial service connections. Python, NumPy, and hash randomization are seeded before import; seed any explicit random generators from the episode context.

See [`worker.py`](../codesign/evaluation/worker.py), [`base_worker.py`](../codesign/evaluation/base_worker.py), and [`base_runtime.py`](../codesign/base_runtime.py) for enforcement and SDK export. Return to [the experiment guide](codesign.md) for commands and all arguments.
