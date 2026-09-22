# Controller interface

Each task provides a `controller.py` exporting `class Controller`. Every episode
imports a fresh module, constructs `Controller(context)`, then repeatedly calls
`control(obs) -> action`. The controller may retain state on `self`; initialization
replaces a separate reset hook. A controller is never given an environment object,
reward callback, evaluator, or simulator runtime. Use only public observations.

[`controller/base.py`](../../controller/base.py) at the repository root defines the public `BaseController` abstract class. Subclass
it and implement `control(self, obs)`; `super().__init__(context)` stores an
independent copy of the metadata. Structural implementations of the same API
remain supported. Context is static configuration; observations are the only
input carrying changing world state. This is an interface contract, not a sandbox.

`context` is a plain dictionary containing:

| Key | Meaning |
| --- | --- |
| `task_id`, `description` | Upstream task ID and canonical public instruction |
| `seed` | Episode seed; use for your own reproducible random generator |
| `control_timestep` | Seconds per control interval |
| `camera_ids` | All enabled robot and workspace RGB observation cameras |
| `joint_ids` | Flat observation vector order |
| `joint_ids_by_robot` | Physical joints belonging to each instance |
| `actions` | Per-instance action `ids`, `low`, `high`, `dtype`, and `joint_target_ranges` |

`obs` is the Gymnasium observation dictionary. Basic observations include flat
`joint_position`, `joint_velocity`, and `joint_effort` arrays in `joint_ids` order.
The default baseline explicitly enables the simulator's `privileged_obs` group
for task state; these observations are permitted simulator API outputs, not
evaluator source. Keys vary by task. Read the logged reset observation and public
task instruction when developing a policy. RGB images are enabled for all declared
robot and workspace cameras by default: `obs['camera_rgb'][camera_id]` is an
`H x W x 3` uint8 RGB array. These exact observation frames are encoded to MP4
by the evaluator. Cameras configured for depth also retain their simulator
`camera_depth` observations.
`--no-privileged-obs` disables task-state observations for an entire comparison.

Return a dictionary with exactly one entry per robot instance. Each value is a
finite vector matching `context['actions'][robot_id]['ids']` and its bounds.
This baseline uses normalized `absolute_joint` actions, not raw radians. A value
of -1 maps to the physical lower joint limit, and +1 to its upper limit.
`context['actions'][robot_id]['joint_target_ranges']` maps direct physical action
IDs to `[lower, upper]` in radians (angular) or metres (linear).
`BaseController.joint_targets_to_action(targets)` clips physical targets to those
limits, normalizes them, and returns vectors in the declared order and dtype.
It rejects logical grippers, which require policy-specific normalized commands.
Arm controls precede logical gripper
controls; a gripper action is not necessarily a physical jaw joint coordinate.
Never infer action order from the observation vector alone. Inspect the supplied
action IDs and bounds. The evaluator converts arrays to the required dtype,
rejects invalid shapes/nonfinite/out-of-bounds actions, and does not silently clip.

```python
from controller.base import BaseController


class Controller(BaseController):
    def control(self, obs):
        positions = dict(zip(self.context["joint_ids"], obs["joint_position"]))
        return self.joint_targets_to_action(positions)
```

This minimal example holds the observed physical pose and requires all action
IDs to be direct physical joints. For logical grippers, build the action vectors
explicitly using the declared IDs, bounds, and dtype. Implement task logic in
`control`; consult `controller/base.py` for the authoritative interface and
normalization behavior.

A subprocess wall-time limit covers import,
initialization, control calls, simulation, and cleanup. Do not spawn subprocesses,
read evaluator/package Python source, use network access, or alter result files.
