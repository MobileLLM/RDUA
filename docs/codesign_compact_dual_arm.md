# Compact two-arm workstation candidate

The current compact candidate lives in `codesign/workstation_desk/layout01/dual_arm/compact5/`.
It preserves the earlier six- and seven-axis candidates. Both arms have five actuated
arm joints (base yaw, shoulder pitch, elbow pitch, wrist pitch, wrist roll) and a
Gloria M gripper. The main link modules are 20 cm long. The shoulder and elbow
connect directly to these links, removing the extra output connectors; the
wrist-yaw joint and its connector are removed. Native actuator profiles remain
unchanged: CyberGear at base and wrist, RobStride03 at shoulder and elbow.

The upper arm is on desktop mount region 1; the lower arm is inverted on underside
region 4. Proposed ownership is upper: desk/shelves/lamp; lower: drawers/trash.
That assignment is a hypothesis, not verified task coverage. In particular,
a five-axis arm cannot independently achieve every six-dimensional tool pose.
The existing full-orientation planner will reject unreachable poses; it does not
yet exploit task-specific orientation freedom. The shorter design also requires
fresh reach and transfer-area validation.

Run the rendering and rest-pose checks:

```bash
uv run python -m codesign.workstation_desk.layout01.dual_arm.compact5.inspect_scene
```

`front.png` and `preview.png` show the actual simulator scene. `inspection.json`
records scene loading and a 0.5-second native-physics home hold for each of the
12 task scenes at seed 0, style01. This is not manipulation success or workspace
coverage validation. The reported chain length sums distances between consecutive
joint origins and the tool; it is not collision-free usable reach.

Experimental controller invocation:

```bash
uv run python -m codesign.demo --dual-arm \
  --robot codesign/workstation_desk/layout01/dual_arm/compact5/robot.yaml \
  --mount codesign/workstation_desk/layout01/dual_arm/compact5/mount.yaml \
  --tasks turn_off_lamp --video --output .cache/codesign/compact5_trial
```

The dual controller serializes arm programs, parks the active arm before changing
ownership, and proposes buffered transfers at a desktop staging point. Buffered
transfers have not succeeded in physical execution. The earlier six-axis
candidate passed the lamp task in `.cache/codesign/dual_arm_v2`, but its bottom
drawer trial failed planning. These results do not apply to the five-axis design.

## Full-suite execution: compact five-axis candidate

Ran all 12 tasks with native physics, layout01/style01, seed 0, and the current
privileged dual-arm controller. Result: **0/12 succeeded**. All attempts stopped
in motion or grasp planning before manipulation began; these were not successful
reaches followed by failed physical grasps. No timeout or runner exception was
reported. The 2,400-step execution budget was not exhausted.

| Task | First failed stage |
| --- | --- |
| `turn_off_lamp` | switch_approach |
| `open_top_drawer` | drawer_approach |
| `open_middle_drawer` | drawer_approach |
| `open_bottom_drawer` | drawer_approach |
| `throw_cyan_cube_to_trash` | 0_pick |
| `put_red_cube_from_shelf1_to_desk` | 0_pick |
| `put_calculator_from_desk_to_shelf2` | prepare_edge_approach |
| `put_pink_cube_from_shelf3_to_desk` | 0_pick |
| `put_yellow_cube_from_drawer1_to_desk` | drawer_approach |
| `put_purple_cube_from_desk_to_drawer2` | drawer_approach |
| `put_orange_cube_from_shelf2_to_drawer3` | drawer_approach |
| `put_blue_cube_from_drawer3_to_shelf1` | drawer_approach |

Artifacts: `.cache/codesign/compact5_all_seed0/summary.json`, per-task
`result.json`, `trajectory.npz`, and `demo.mp4`. All 12 videos are failed-attempt
recordings. Executed robot and mount hashes match the compact candidate YAMLs.

Additional diagnostics used the same switch/drawer approach positions while
removing orientation constraints. A collision-free lamp approach endpoint was
found. For all three drawer approaches, position error could be made negligible,
but none of 96 starts produced a collision-free endpoint. These endpoint checks
do not establish path connectivity, motor feasibility, or impossibility after
finite search. See `position_diagnostics.json` in the artifact directory.

The result evaluates this geometry, mounts, grasp candidates, and controller
together. It does not prove all five-axis embodiments are inadequate. Next steps
are task-specific orientation freedom for five-axis motion and revisiting lower
arm mounting/link arrangement to find collision-free drawer access. Revalidate
shared transfer access before claiming multi-arm object-transfer coverage.
