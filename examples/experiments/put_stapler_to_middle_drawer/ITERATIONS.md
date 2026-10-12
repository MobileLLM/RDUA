# Controller iteration evidence

Task: `put_stapler_to_middle_drawer`, workstation `layout01/style01`, seed 0.
Hardware is the existing workstation candidate 0012 embodiment. These are direct
single-task controller experiments, not full-suite robot-design evaluations.
The task requires placing the released stapler inside the middle drawer **and
closing it**. Success is taken only from the simulator's public step information.

Evidence is retained under `manipulation_tools/data/stapler_validation/`.

## Attempt 01

Cold export took 4.53 seconds; service registration/preparation took 84.30 seconds.
The real VLM correctly identified the middle of three depth-segmented handles,
but guessed a tool orientation without the calibrated finger transform. Its
three IK targets were unreachable. Interrupted at step zero after preserving the
failed calls. Added generic `parallel_jaw` proposals that align registered pads
to observed cloud bounds and supplied orthogonal grasp axes.

A focused sensor/IK probe confirmed the resulting handle contact pose and a
10cm frontal pregrasp were reachable. No mechanism movement or success claimed.
Warm export/preparation measured 0.48 + 0.14 seconds.

## Attempt 02

Warm setup: 0.57 + 0.14 seconds. The VLM used the new calibrated handle proposal,
observed the desk, checked staging poses, and reached an overhead frontal staging
pose at step 346. It lowered to handle height at step 490; position error was
0.85mm, but terminal wrist rotation error 0.033rad exceeded the 0.03rad gate.
The actor inspected the result and reached frontal pregrasp at step 558.

Changes prepared for the next iteration: static authored desk, shelf, and cabinet
root boxes in the planner; 800x600 RGB-D rendering to reduce repeated capture
cost; a 0.16rad bounded joint bias allowance for the heavier workstation wrist;
periodic compact progress records. These changes do not alter task success
criteria or physics assets.

The close/pull sequence reached step 602, but fresh segmentation showed the
middle drawer front moved only about 5mm after a 50mm pull. The actor detected
the failed retention, released, and retreated. Its next grasp was shallower,
which did not address the observed slip. Interrupted at step 836 to test deeper
engagement. Preserved all events and camera frames.

## Attempt 03

Warm setup: 0.58 + 0.18 seconds. Testing a 10mm deeper pad placement, the static
collision scene, faster free-space motion, 800x600 calibrated depth images, and
a larger bounded wrist bias allowance. Reached and closed on the handle at step
133 (versus step 592 previously). Several vertical-jaw grasps still slipped.
Interrupted at step 443 after repeated failed handle retention.

## Contact diagnostics

A deterministic diagnostic using the same VLMController/tool execution layer
(first probe had an argument-schema error; retained separately) pulled at
speed_scale=0.05. Camera-derived middle-handle bounds moved from Y=-0.28156 to
Y=-0.31939, about 38mm, after a 60mm commanded pull. Measured jaws were nearly
fully closed afterward, consistent with losing the handle. This separates
partial physical progress from a successful grasp. The diagnostic does not
attempt the stapler transfer or claim task success.

Added a fourth oblique RGB-D view below the desk. Testing horizontal jaw closure
across the front/back of the handle, with a lateral approach and partially closed
jaws to fit the handle-to-front-panel gap.


The lateral hook pregrasp had no valid path in two diagnostics. A tilted approach
`[0,1,-1]`, closing axis `[0,1,1]`, 40mm preshape, and slow pull retained the bar:
56mm observed motion for a 60mm command. A full 380mm pull then visibly opened
the middle drawer while retaining the handle (step 608). Evidence:
`tilted_handle_probe/` and `tilted_full_pull_probe/`. This is a prerequisite
success, not a completed stapler task.

## Multiple-view integration

The original distant side view failed to detect the stapler even at confidence
0.25; fusion correctly returned an error instead of fabricating a second view.
Added a closer `desk_side` RGB-D camera. `multiview_tool_check03` fused 2,700
observed world points from two cameras, generated learned grasps, found five
reachable candidates, and planned trajectories successfully. No motion executed.

## Attempt 04

Real VLM episode with the tested tilted handle strategy and four selected RGB-D
views (`rear_upper`, `rear_lower`, `desk_side`, `drawer_side`). Warm setup
0.43 + 0.17 seconds. The actor chose a high staging pose (1.05m) and reached it,
but both Cartesian and joint descent attempts failed planning. A recovery branch
reached its position but had a 1.09rad tool-roll error. Interrupted at step 166.
Changed the guidance to use observed grasp-relative staging offsets from the
successful diagnostic, avoiding the demonstrated unusable high branch.

## Attempt 05

Real VLM episode with the same calibrated tools and observed grasp-relative
staging. Opened the drawer and completed that subgoal. Pickup approaches then
collided with the lamp, which was absent from the static scene. Images at steps
995 and 1141 show contact; tool rotation/position errors persisted. The episode
exhausted all 2,400 steps with simulator success=false. This is a collision-scene
coverage failure, not evidence that the stapler was unreachable.

Expanded registration to authored root/fixed-descendant geometry of all fixed
fixtures, plus floor/walls. Consolidated intricate non-target primitive groups
and the lamp base into conservative boxes to respect the service's 128-obstacle
limit; retained the narrow lamp stem, shade, and hollow cabinet. The expanded
scene still found five reachable learned stapler grasps and valid trajectories
in `full_scene_tool_check04/`. Warm setup remained 0.59 + 0.31 seconds.

## Attempt 06

Real VLM episode with full fixed-fixture coverage, the tested vertical pickup
clearance, and fresh held-object capture. Opened the drawer at step 575, picked
up the stapler at 835, and refreshed its observed held relation at 845. A further
lift retained it at 863, but after forward transport at speed_scale=0.5 the
step-907 image shows apparently empty fingertips. Subsequent upper-view SAM
queries also returned no stapler; the actor nevertheless continued transport.
Interrupted at 1239 with success=false to investigate retention and add an
explicit visual retention gate. Joint-space planning recovered a lateral route
that failed Cartesian planning; this did not establish retained-object transfer.

Scene contract test passed, plus 78 controller/tool regression tests. Warm setup
for this episode took 0.62 + 0.30 seconds.


A separate `pickup_probe/` diagnostic fused the two desk views, generated eight
learned candidates, checked contact/overhead reachability, and lifted a retained
stapler in 86 steps. The stapler visibly rotated into a hanging orientation.
Added `capture_grasp` to record a fresh cloud against simultaneous measured tool
pose for placement, with tests rejecting stale geometry and checking hanging
object clearance. No simulator object pose is used.

## Transport diagnostics and attempt 07

`slow_transport_probe/` stopped on an overhead wrist error before pickup.
`slow_transport_probe02/` used fused measured bounds with a calibrated top pinch
(approach [0,-0.22,-0.976], closing [1,0,0]). Pickup, a 20cm lift, and a 50cm
forward transfer at speed_scale=0.1 retained the stapler in the step-381 image.
SAM missed the small held object in the upper view despite clear visual evidence.
This is a transport diagnostic, not task success. Attempt 07 uses this pinch,
slow carrying, visual retention checks after each carry, and joint-space recovery
when a straight path cannot be planned. Pickup succeeded at step 735 and the
forward carry retained the stapler at 888. The subsequent sideways carry lost it
by 1042; the actor detected the loss and replanned. Interrupted at 1042 with
success=false. Slower motion alone did not establish reliable retention.

## Gripper physics investigation

User requested tracing the normalized gripper action into applied force and
investigating low-level contact physics. Diagnostic telemetry is kept outside
controller observations. No task criteria, production physics, or hardware were
changed. See `GRIPPER_PHYSICS.md` for the action mapping, measured forces, and
controlled action-replay comparisons.

The actual fully-closed squeeze measured approximately 1.65 N per jaw (100 N/m
position control, 5 N ceiling). Baseline lost contact at step 463, and a stationary
hold also lost contact at 485. More friction, more stiffness, or torsional contact
resistance alone did not fix retention. Elliptic cones alone delayed loss to 637.
Elliptic cones with impratio=10, and independently NoSlip iterations=10 with the
original cone, both retained the same observed grasp through 1135 steps: the
identical carry plus 30 seconds of additional holding. Both successful replays
exactly matched baseline jaw positions before the intervention. Production physics
remain unchanged; these results isolate contact behavior and do not claim drawer
task success.

## Attempt 08: elliptic contact cone and impratio=10

User authorized applying the tested solver settings to the example and running
another full-task episode. Setup now configures elliptic cones and impratio=10
before reset, and prints the settings. Friction coefficients, jaw gains/limits,
robot geometry, task criteria, and controller guidance are unchanged from attempt
07. The scene test checks that both settings survive reset.

Warm setup took 0.72 + 0.32 seconds. Opened the middle drawer at step 578,
lifted the stapler at 825, and retained it through forward and sideways carries,
descent, and the approach to insertion. Unlike attempts 06/07, no carry slip was
observed. The public report remained success=false at the 2,400-step limit;
release and drawer closure were not reached. Several trajectory endpoints reached
their positions within 0.13mm but missed the tool-axis rotation by 0.29–1.18rad,
spending 60 settling steps each. The moving stapler and drawer are absent from
the planner collision model, so contact interference remains a possible cause.
This full episode supports improved retention, not complete task success.

## Attempt 09: allow the remaining insertion and closure sequence

Keep solver, controller guidance, and hardware unchanged. Increase the direct
example episode budget to 4,000 steps to determine whether the visually verified
retention and insertion recovery can complete placement and closure. This changes
the experiment time budget, not the task success criteria. Outcome pending.
