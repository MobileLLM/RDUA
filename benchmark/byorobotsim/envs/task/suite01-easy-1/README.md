# Door tasks

This suite uses workspace `01_door` (`workspace_type: door`). Each Python task
has a matching YAML manifest containing its canonical language and reset pose.

| Task | Reset hinge pose | Successful final pose |
| --- | --- | --- |
| `open_door` / `OpenDoorTask` | Fully closed, 0 rad | Within 2% of fully open (at least 88.2° within the physical limits) |
| `close_door` / `CloseDoorTask` | Fully open, upper hinge limit (90°) | Within 2% of closed (at most 1.8° within the physical limits) |

The evaluator reads every door hinge: `door/door_hinge` in all layouts, plus
`door/door_hinge_right` in `layout02`. Both leaves in `layout02` start at the
task's reset endpoint and must each reach the target within 2% tolerance at the
same time. Completing either leaf alone does not succeed. Opening percentage is
computed from each hinge's own asset limits without clamping; intermediate poses and
large overshoots fail. Non-finite positions fail the task. Success describes the
current final pose, with no velocity or dwell requirement. Threshold comparisons
allow float32 rounding error for consistent results across engines. Each successful
episode awards one sparse reward of 1 and terminates; reset restores the YAML
pose and clears reward bookkeeping. Privileged observations expose only
`door_joint_state` and `door_joint_target`, each a float32 array in radians with
shape `(2,)` in `layout02` and `(1,)` otherwise. Entries follow `info["door_joint_ids"]`,
with `door_hinge` first. Targets are the fully open or closed hinge endpoints.
Info and evaluation metrics include `<joint_id>_position_rad`,
`<joint_id>_open_percent`, and `<joint_id>_error_percent` for each hinge.
`door_open_percent` and the singular position/limit fields retain their primary-hinge
meaning; `door_error_percent` reports the largest error across all leaves.

Use the stable, unnumbered Python import:

```python
from byorobotsim.envs.task.door import OpenDoorTask, CloseDoorTask

env = OpenDoorTask(
    robot_path="byorobotsim/envs/robot/door_robot.yaml",
    mount_path="examples/workspace/door.mount.yaml",
)
observation, info = env.reset(seed=0)
env.close()
```

Run from the repository root to check both tasks headlessly:

```bash
uv run python examples/task/validate_01_door.py
uv run python examples/task/validate_01_door.py --engine sapien
```

The validator covers all three layouts and places native hinges at known poses to check initial states,
endpoint tolerances, intermediate poses, overshoots, Gymnasium termination,
single success rewards, repeated resets, and either leaf completing alone in `layout02`. This verifies evaluation rather
than demonstrating a robot controller.

Preview the task's initial scene in the scene browser:

```bash
uv run python examples/viewer/view_scene.py --suite suite01-easy-1 --task open_door
uv run python examples/viewer/view_scene.py --suite suite01-easy-1 --task close_door
```
