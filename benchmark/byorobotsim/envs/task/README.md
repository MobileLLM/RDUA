# Task suites and observations

Each directory under `byorobotsim/envs/task/` is one task suite, named
`suiteNN-<difficulty>-<number>`, for example `suite06-medium-2`. `NN` is its
workspace number; difficulty is `easy`, `medium`, or `hard`; the final number
identifies a suite within that workspace. A suite uses exactly one workspace,
and a workspace can have several suites.

Each suite declares `id`, `workspace`, `workspace_type`, `difficulty`, `number`,
a human-readable `name`, and the required end-effector profile `eef_tool` in
`suite.json`. Suite discovery and the catalogue validate this document against
`byorobotsim/schemas/task.suite.schema.yaml` and check that the tool is installed.
`eef_tool` is one string shared by every task in the suite: `polish_pad` for
counter wiping, `driller` for wall drilling, and `parallel_gripper` for the other
current suites. For example:

```json
{
    "id": "suite03-easy-1",
    "workspace_type": "counter_wiping",
    "workspace": "03_counter_wiping",
    "eef_tool": "polish_pad",
    "difficulty": "easy",
    "number": 1,
    "name": "Counter Wiping 1"
}
```

The suite's task YAML documents must all
use that `workspace_type`. Task IDs are globally unique. Every task has a
same-stem snake-case Python module and YAML document, and belongs to that
suite's `TASK_TYPES` registry. Import a suite using underscores, for example
`byorobotsim.envs.task.suite06_medium_2`. Legacy workspace imports such as
`byorobotsim.envs.task.parallel_shelves` aggregate all its suites. Resolve paths
with an explicit suite ID when the workspace has multiple suites.

Shared private helpers and normalized object assets may remain in the first
suite. Other suites import those helpers and reference the asset paths relative
to their own YAML source; assets are not duplicated. Sequence evaluators sample
intermediate operations at every physics tick and clear their history on reset.
Each task has one Python module and one YAML ground-truth document with the
same stem; for example, `open_door.py` and `open_door.yaml`.


Enable `RobotGymnasiumConfig(allow_privileged_obs=True)` to receive these fields
under `obs["privileged_obs"]`. They are absent when the option is false.
Every value is a NumPy `float32` array. A frame or pose has shape `(7,)` and
stores `[x, y, z, qw, qx, qy, qz]`: world position in metres followed by a WXYZ
quaternion. Joint field shapes and units are declared in YAML: hinge positions use radians;
slider positions use metres.

## YAML declarations

Declare each task's extended observation interface in its ground-truth YAML:

```yaml
extended_observations:
    door_joint_state:
        shape: [1]
        description: Live angle of the selected door hinge in radians.
    door_joint_target:
        shape: [1]
        description: Desired door hinge angle in radians.
```

Mapping keys are the exact keys returned under `obs["privileged_obs"]`.
Each entry requires `shape` and `description`; all values are float32 arrays.
Shape dimensions are positive integers, except a leading `N` may declare a
variable number of rows, including zero. Wiping declares `shape: [N, 7]`.
Tasks without extended observations can omit the mapping or use `{}`.

The catalogue uses these declarations to show a key/dimension/description table
inside each expanded task card. Python still defines Gymnasium spaces and
computes live values. Keep the YAML and Python interface synchronized;
`examples/task/inspect_observations.py` checks exact key sets, shapes, and dtype
against YAML in addition to checking observation-space membership.

## Fields by suite

| Suite / operation | Extended observation fields |
| --- | --- |
| Door: open / close | `door_joint_state`, `door_joint_target` |
| Assembly line: box transfers | `box_frame`, `target_surface_frame` |
| Counter wiping: all tasks | `spot_frame`, shape `(N, 7)` |
| Laboratory: incubator open / close | `door_joint_state`, `door_joint_target` |
| Laboratory: tube / glass transfers | `object_pose`, `target_surface_frame` |
| Server rack: all tasks | `door_joint_state`, `door_joint_target` |
| Server rack: control sequences | Required `green_button_pose`, `yellow_button_pose`, and/or `red_switch_pose` |
| Server rack: both red switches | Left `red_switch_pose` and `right_red_switch_pose`, plus left door state/target |
| Parallel shelves: can transfers | `object_frame`, `target_surface_frame` |
| Laboratory / machine: ordered workflows | `sequence_state` plus object and door/drawer fields |
| Machine tending: drawer tasks | `drawer_joint_state`, `drawer_joint_target` |
| Two chambers: combined workflows | `sequence_stage`, button/door frames and travel, cassette/slot frames |
| Wall drilling: all tasks | `hole_frame`, shape `(N, 7)` |

Door targets are desired angles, not success tolerances. The door suite targets
the asset's fully open or closed endpoint; incubator and rack doors target
`pi / 3` for opening and zero for closing. Evaluation retains its existing
endpoint tolerances and opening thresholds. Rack sequences that finish closed
change their door target from `pi / 3` to zero after the required button events.

Object frames identify the selected workpiece's live root pose. Shelf transfers
expose the selected can; arrangements expose all can and goal frames. Destination frames resolve the authored region
against its current supporting entity or link, including its orientation.
Rack control poses (`green_button_pose`, `yellow_button_pose`, and `red_switch_pose`)
are the required moving links' live origins and orientations, as authored by the
asset. They are not end-effector targets or fixed press directions.
The two-switch task names the left rocker `red_switch_pose` and additionally
exposes `right_red_switch_pose`; its inherited door fields refer to the left rack.
The hole frame originates at the mouth: +X follows panel +X, +Y follows panel -Z,
and +Z points along panel +Y into the bore. Drilling returns one row per remaining
target, preserving target order; completed holes disappear. The hole-5 withdrawal
task retains its row until the entire rod clears the panel by 5 mm. Completion
returns `(0, 7)`, and reset restores all targets.

## Wiping targets

`spot_frame` contains the world frames of remaining target centers. Its X/Y axes
follow the plate and +Z points out of the top face. Position the pad's working
face at a target center and align its normal toward the plate to cover the
complete target. A contact pose still requires the robot's tool geometry and
kinematics; reaching a point without physical pad contact does not clear it.

A colored spot contributes one row until fully covered by a contacting pad.
Surface wiping divides the existing inset square into cells with side length
at most `(pad_diameter - 0.02) / sqrt(2)` metres. Each cell's diagonal fits within
the bundled 100 mm pad with at least 10 mm radial clearance at its center.
All four cell corners must lie inside a contacting pad cylinder before that
cell disappears. Circular spots require containment of the entire disk,
including its rim. Contact checks allow 1 mm axial solver compliance.

Cleared rows disappear in stable grid order. Completion returns an empty
`float32` array of shape `(0, 7)`. Gymnasium declares this variable-length array
as `spaces.Sequence(frame_space(), stack=True)`; consumers must handle changing
N, including zero. Reset restores all rows and reproduces seeded spot placement.
Coverage and other evaluator diagnostics remain in `info` rather than these
controller observation fields.

## Inspect the live interface

From the repository root:

```sh
uv run python examples/task/inspect_observations.py
uv run python examples/task/inspect_observations.py --suite suite03-easy-1 --task wipe_red_spot --values
uv run python examples/task/inspect_observations.py --suite suite07-medium-2 --engine sapien
```

The example resets each selected task, holds its initial joint targets for one
control step, verifies observation-space membership and YAML declarations,
and prints field shapes.
Use `--steps 0` for reset-only inspection. The default is `layout01` / `style01`;
other layouts must support the example robot's declared mount.
