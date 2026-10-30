# Workstation layout01 reference robot

The reference setup is in `codesign/workstation_desk/layout01/`. It targets all
12 currently registered `workstation_assistant` tasks in `workstation_desk`,
`layout01`, initially using `style01` and seed 0. It is a geometrically screened
candidate for GraphCodeController development, not a demonstrated all-task solution.

## Configuration

- `robot.yaml`: seven CyberGear revolute joints and one Gloria M parallel gripper.
  Based on the existing benchmark ArmBot chain, with an additional shoulder-roll
  joint and a two-cube shoulder output to avoid housing overlap. Upper arm and
  forearm are each three 10 cm cubes. Actuator and gripper profiles are unchanged.
- `mount.yaml`: one instance named `assistant`, using hardware key `robot`, fixed
  by `base_yaw_joint:-z` to `robot_mount_1` at region offset `[0, -0.32]` metres.
  The attachment surface is at world `[0.3875, -0.32, 0.75]` metres. The base
  housing center is 5 cm above it. The front-edge mounting leaves access around
  the desktop to the drawer fronts. Initial shoulder pitch is `-pi/2`, elbow pitch is `pi/2`, and wrist
  pitch is `-pi/2`; the remaining arm joints start at zero. This folds the arm
  above the free desk area with the gripper open, within the workspace views.
- `reference.yaml`: descriptive manifest, explicit task list, tool/gripper IDs,
  and arm joint order. Its paths are relative to its own directory; it is not a
  new simulator configuration format. No loader is implied.
- `preview.png`: the three workspace cameras at reset in the book-transfer task.
  No wrist camera is added to this reference robot.

The intended operations include pressing the lamp switch, opening each drawer,
transfers between the desk/shelves/drawers, and depositing the bottle in the bin.
The bottle evaluator requires containment, support, release, and settling; despite
its task name, ballistic throwing is not required. Shelves should be approached
from the front, and only the drawer needed by an operation should be opened.

## Loading

From the repository root:

```python
from pathlib import Path
from byorobotsim.envs.task.registry import TASK_REGISTRY
from byorobotsim.sim import RobotGymnasiumConfig, SimulationConfig

root = Path("codesign/workstation_desk/layout01")
task = next(cls for cls in TASK_REGISTRY["workstation_assistant"]
            if cls.TASK_ID == "put_red_cube_from_shelf1_to_desk")
env = task(
    robot_path=root / "robot.yaml",
    mount_path=root / "mount.yaml",
    workspace_layout="layout01",
    workspace_style="style01",
    sim_config=SimulationConfig(headless=True, timestep=0.00025),
    gym_config=RobotGymnasiumConfig(allow_privileged_obs=True),
)
try:
    obs, info = env.reset(seed=0)
    # Actions are keyed by "assistant": seven arm joints plus one logical gripper.
finally:
    env.close()
```

Use `uv run python ...` to run Python in this repository.

## Validation and limits

Reproduce the diagnostic with:

```bash
uv run python -m codesign.workstation_desk.layout01.validate
```

`validation.json` records YAML hashes, all task IDs, target positions and successful
joint witnesses. Both documents pass their schemas and native scene construction.
All 12 scenes pass a 0.5 second initial-pose hold (less than 0.05 rad arm drift and
no robot penetration deeper than 0.2 mm at sampled control ticks). All 26 approach
points have position-only IK witnesses within 5 mm and pass native collision
screening at those endpoints. The search uses at most 96 starts per point and
restricts each arm joint to the native limits intersected with `[-pi, pi]`.

These probes are not grasp annotations. They leave orientation unconstrained and
do not demonstrate continuous paths, grasp retention, payload capacity, switch
contact, drawer actuation, release, or full task success. Home contact checks are
sampled every 0.05 seconds, not at every physics substep. Drawer/object states are
edited kinematically for geometric probes only; this is not physical execution.
Drawer handles are checked at closed, halfway, and fully open positions. Targets
sample representative approaches, not entire spawn or goal regions. Other styles
and seeds remain unvalidated. The suite is currently fixed to style01 because the
handle approach offsets are taken from its drawer asset.

The next step is to author object/handle grasps and verify a complete physical
pick-and-place with GraphCodeController before freezing this as a working baseline.
