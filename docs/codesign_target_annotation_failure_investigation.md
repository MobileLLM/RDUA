The target annotation failures support improving geometry grounding, contact feedback,
and pose validation. They do not show that arbitrary TCP motion is insufficient:
the existing primitives can execute useful grasps when given appropriate poses.
Several failures are also caused by slip, incorrect articulation trajectories,
unchecked prerequisites, and interrupted model requests.

Investigation date: 2026-10-27. This report examines the saved October 26 runs
under `.log/target_annotations`, the existing `.log/drawer-slip-investigation`
artifacts, and the current implementation. Historical logs and current source
differ; the distinction matters for interpreting fixes and replay results.

**What the recorded outcomes establish**

The [representative summary](../.log/target_annotations/representative/stream-validation-01/summary.json)
contains two successful tasks with successful replay, seven terminal infrastructure
errors, and one pending task. The pending snack-box task has two completed failed
attempt reports and a third generated program without a completed report.

| Task | Completed program attempts | Physical/program evidence |
| --- | ---: | --- |
| Workstation top drawer | 3 | First pregrasp intersects desk by 15.8 mm; second attempt reaches 0.306 m of 0.420 m travel; third is accepted at 0.413 m and replays successfully. |
| Bottle to trash | 1 | Accepted and replayed; grasp, lift, transfer, insertion, release, and settling all execute. |
| Lamp off | 2 | First attempt exceeds 6 mm penetration; second contacts the housing and moves the switch toward positive/on angles, then returns to +0.20 rad. |
| Eraser from drawer | 1 | Drawer never opens; program nevertheless attempts to reach inside, and the pregrasp intersects the desk by 35.8 mm. |
| Stapler into drawer | 3 | Handle pull penetrates drawer; next attempt contacts desk during insertion; final attempt stalls at about 15.8 mm of middle-drawer travel. |
| Pantry top drawer | 2 | First exhausts 150 primitives; second loses contact after about 50.8 mm of a required 300 mm slide. |
| Microwave door | 0 | Model-service failure before a program executes; no evidence about physical feasibility. |
| Fridge door | 2 | Finishes at 0.210 rad and 0.027 rad against a 1.745 rad target; repaired path keeps the hand orientation fixed. |
| Snack box to counter | 2 | First never opens drawer and targets a pregrasp inside the coffee machine; second stops when drawer travel is only 42.1 mm. |
| Mug to coffee machine | 2 | First program is empty/invalid; second grasps and lifts the mug, then proposes a goal with 11.9 mm carried-mug penetration into the machine. |

Across these 18 completed attempts, there are two accepted reports, seven
collision/penetration/contact failures, seven progress/final-goal failures, one
primitive-budget failure, and one program-validation failure. These are immediate
failure categories, not independent root causes. Replays are excluded from this
count. Two earlier standalone workstation runs add two failed cube grasps and one
failed drawer transfer plan, then stop on critic-service errors.

The representative infrastructure errors report an incomplete chunked read; the
earlier standalone runs report HTTP 504 critic errors. Thus the snapshot is not
a completed ten-task, five-attempt capability evaluation. The current
[repair loop](../codesign/target_annotation/loop.py) already continues after critic
failure, unlike those earlier standalone logs. No fresh model-service evaluation
was performed for this investigation.

**The clearest pose-selection failure: the cube is grasped in empty space**

The earlier [cube run](../.log/target_annotations/workstation_assistant/20261026T140415.819777Z-3d13910a-01ea-4202-81b8-9e3e0177e7fb/context.json)
supplies a body-frame origin near z=0.7515 m and local mesh corners spanning
approximately -0.00052 to +0.05033 m in Z. The body origin is near the bottom,
not the geometric center. After settling, the cube top is approximately 0.80074 m.
Its width across the chosen closing axis is about 48.8 mm, within the nominal
70 mm jaw opening.

The generated programs request downward TCP heights of 0.932 m and 0.875 m.
Inspection of the current compiled hand collision meshes places the furthest
finger extent about 5.8 mm beyond the documented TCP along local +Z. Therefore
the repaired 0.875 m pose still leaves the lowest finger geometry approximately
68 mm above the cube. The first pose misses by approximately 125 mm. Both saved
close boundaries show fully closed fingers and zero robot-object contacts.

This is not evidence of poor Cartesian tracking: the recorded cube traces end
with approximately 0.033 mm position error. The commanded target itself is wrong.
The 0.13 m root-to-TCP offset also agrees with the compiled hand's approximate
fingertip convention; there is no demonstrated missing 65 mm fixed-joint offset.

The first critic labels the body origin a measured "center" and recommends a
"modest lower final height" rather than computing the required contact band. The
next program queries the object pose but still hard-codes z=0.875 m. Merely adding
an object-pose query does not ensure that the code uses geometry correctly.

A fresh controlled comparison used the existing physical environment and
`PrimitiveController`, with identical approach/close actions except for final
TCP height. It made no model calls and changed no physics or evaluator settings:

| Final downward TCP height | Grasp after close | Grasp after 120 mm lift |
| --- | --- | --- |
| 0.875 m, copied from logged repair | False | Lift skipped |
| 0.781845 m, initial measured mesh top minus 20 mm | True | True |

The lifted cube's body origin reaches z=0.869917 m, approximately 119.5 mm above
its settled origin. This validates the grasp-and-lift segment, not the full
cube-to-shelf task. The diagnostic runs in process without the isolated worker or
video recording, while using the same controller and physical stepping.

Reproduction and measured boundaries:

```bash
PYTHONPATH=. uv run python .log/target-annotation-investigation/geometry_probe.py
```

See [probe source](../.log/target-annotation-investigation/geometry_probe.py) and
[probe results](../.log/target-annotation-investigation/cube_grasp_probe.json).
The comparison uses a prescribed final approach for both heights, so it isolates
height selection rather than claiming to reproduce every original planner action.

**Several other failures require more than a better initial TCP pose**

The [pantry drawer attempt 2 boundaries](../.log/target_annotations/representative/stream-validation-01/pantry_assistant/pantry_open_top_drawer/attempts/002/boundary_states.json)
show bilateral handle contact after close, with finger joints around 7.8 and
7.6 mm. The pull moves TCP Y from approximately -0.030 to -0.334 m while the
drawer advances only 0.050845 m. Both fingers subsequently close almost completely
and contact disappears. Another 40 mm pull produces no further drawer motion.
The initial pose establishes contact; retention during pulling fails.

Existing [friction ablations](../.log/drawer-slip-investigation/probe.py) provide
additional evidence. The same pantry program reaches 50.8 mm with baseline
friction, 130.6 mm with finger friction 1.5, and 300 mm with friction 2.0. Increasing
the requested joint gain to 2000 leaves the baseline result unchanged; changing
contact stiffness or enabling the no-slip solver does not achieve full travel.
These are archived diagnostic results, not fresh experiments in this investigation.
They show sensitivity to contact mechanics; choosing friction 2.0 should require
physical calibration rather than serving as a general remedy for failed programs.

The [fridge attempt 2 program](../.log/target_annotations/representative/stream-validation-01/pantry_assistant/open_fridge_door/attempts/002/program.py)
computes an arc around the hinge but appends the same quaternion at every point.
A rigid handle grasp requires the relative hand-to-door transform to remain
consistent through both translation and rotation. During execution the door
initially advances, then stalls; the final corrections reduce the angle from
about 0.082 to 0.027 rad. Smaller steps alone do not repair that trajectory.
An archived [rotating-hand experiment](../.log/drawer-slip-investigation/fridge_rotating.py)
reaches a peak 1.718 rad and ends at 1.672 rad, still failing its completion
assertion. That experiment also changes path construction and uses a different
recorded contact configuration, so it is supporting evidence rather than a clean
orientation-only comparison.

The [lamp attempt 2 boundaries](../.log/target_annotations/representative/stream-validation-01/workstation_assistant/turn_off_lamp/attempts/002/boundary_states.json)
show contact with `lamp/root` before contact with `lamp/switch`. The switch then
moves toward positive angles rather than the required negative/off angle.
The resolved interaction geometry in its saved context contains four bezel boxes
but omits `rocker_collision`; the rocker is available only in the raw asset XML.
The current name filter in `prepare_context` is based on geom names containing
handle/pull/button/switch/knob, which can omit an interaction surface named
"rocker" while including its surrounding housing. Slowing down and pressing
farther at the wrong surface does not correct this.

The eraser and first snack-box programs continue after ineffective drawer pulls.
Their drawer joints remain essentially zero at release, so the object is still
under surrounding furniture when the next pregrasp is attempted. These are
missing prerequisite checks as well as bad downstream poses. A planner cannot
route to an endpoint that intersects the desk or coffee machine.

**Where the API makes reliable selection unnecessarily difficult**

The current [public API](../codesign/target_annotation/context.py) exposes arbitrary
SE(3) poses, measured entity/link poses, joint positions, and a grasp boolean.
That is enough to express the desired motions, but it leaves much of pose
construction and diagnosis to generated arithmetic and qualitative image reading.

| Gap | Why it matters | Smallest useful addition |
| --- | --- | --- |
| Entity origins have no center/contact semantics | The cube origin is near its base; a queried pose does not describe a grasp surface. | Consistent world/local collision bounds and explicit frame metadata for every entity/link. |
| Mesh geometry is not self-contained in context | `geometry_xml` exports only `worldbody`; mesh asset definitions/vertices are omitted, while programs cannot read asset paths. `object_corners` is an optional, task-specific field. | Compact resolved collision geometry or bounds keyed by entity/link/geom, refreshed from current state. |
| Hand profile lacks explicit contact-pad frames | Bbox and sweep-volume hints do not specify which physical pad points will contact a small rocker or handle. | Measured finger-pad frames/surfaces and hand envelope as a function of opening, relative to the commanded TCP. |
| No non-executing pose/path check | A colliding candidate generally consumes an attempt or latches a failure; the code cannot cheaply compare nearby candidates. | `check_pose` / `check_path` on copied simulation data, with collision pairs, signed clearance, intended contact locations, and carried-object geometry. |
| No detailed contact/gripper query | The critic can inspect boundaries, but the executing program cannot query actual finger openings, per-finger contacts, contact geometry, or forces. | `gripper_state`, `contacts`, and link-specific `grasp_state`, including relative-pose drift and contact loss. |
| Grasp predicate is only a short stability heuristic | It checks bilateral contact and relative translation over recent ticks, not force closure, relative orientation, or resistance to a pull. Articulated handles are excluded from automatic free-object carry-loss checks. | Report the component measurements and monitor intended handle contact/progress during interaction. |
| Relative pose references resolve once | A link-relative endpoint is converted to world coordinates at primitive entry; it does not attach the trajectory to a moving door. | Tested compose/inverse/quaternion helpers and a physically executed joint-following trajectory helper that preserves the measured grasp transform. |
| Contact permissions cover an entire entity | Allowing `lamp` permits shallow housing contact as well as switch contact; planner exemptions are broader than the desired finger/surface interaction. | Contact specifications keyed by robot link and target geom/link, with explicit depth/force limits. |

Some groundwork already exists in
[geometry extraction](../codesign/tools/geometry.py),
[frame composition](../codesign/tools/scene.py),
[collision proximity](../codesign/tools/local_collision.py), and the
[transfer planner](../codesign/target_annotation/primitives/motion.py).
These helpers would need adaptation and explicit contracts before exposing them
to annotation programs.

There is also a feedback bottleneck between attempts. The code generator receives
initial images, previous source, reports, and critic prose; it does not directly
receive the latest structured boundary measurements or execution images. Current
critics receive the latest six boundaries, which can all occur long after the
original contact loss. The older cube critic received no boundary states at all.
Include measurements around the first ineffective interaction and the failure,
and pass those measurements directly into the repair code request.

The default 12 mm position tolerance and 0.12 rad orientation tolerance are also
coarse compared with millimeter contact features and the 6 mm penetration limit.
Contact-specific tolerances would improve the contract. They are not the measured
cause of the cube failure, whose final tracking is much more accurate already.

**Recommended order of work**

1. Add structured, frame-explicit geometry and read-only pose/path preflight.
   Support full-hand and carried-object checks, and include the actual rocker
   surface rather than relying on geom-name keywords. Let the agent rank and
   reject several local candidates before executing one.
2. Expose actual finger/contact state and monitor articulation progress during
   contact motion. A primitive should return a structured stopped/stalled/lost-
   contact outcome for recoverable interaction failures, while preserving hard
   safety failures and the independent canonical evaluator.
3. Provide tested geometric construction helpers: grasp-frame alignment, pose
   composition, and hinge/slide trajectories preserving a measured grasp
   transform. A joint-follow helper must move the hand through physical contact,
   not set the fixture joint directly.
4. Pass selected numerical execution evidence directly to the repair generator.
   Preserve established success checks and add explicit drawer-open prerequisites
   before extraction/insertion. Enforce progress rather than repeating pulls
   after contact is gone.
5. Rerun a complete regression after service recovery and pin the code, hand
   meshes, collision parameters, and execution configuration in each run artifact.
   Archived ablations include cases where canonical success is true but a
   penetration error also occurs; those are not accepted executions. An earlier
   accepted/replayed program is not proof of acceptance under later physics.

Useful follow-up comparisons are the same tasks/seeds/model with: baseline;
geometry plus preflight; detailed contact feedback; and joint-follow helpers.
Separate service completion rate, first-attempt physical success, success within
five program attempts, and replay acceptance. Record the first failed prerequisite,
contact loss, and proposed-candidate rejection counts.

The strongest demonstrated improvement here is already achievable with the
existing motion primitives: derive the cube grasp from measured collision geometry
and it grips and lifts successfully. Generalizing that result calls for making
geometric reasoning and interaction feedback available as reliable APIs, rather
than expecting each generated program to reconstruct them from XML and images.
