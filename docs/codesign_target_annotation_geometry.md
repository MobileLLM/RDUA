# Target annotation geometry and preflight API

The annotation worker exposes six read-only queries backed by the compiled MuJoCo
scene. They help generated programs select and reject TCP candidates before
executing motion. All distances are metres and quaternions use WXYZ ordering.

## Geometry

```python
obj = api.geometry("rubik_cube")
switch = api.geometry("lamp", link="switch")
hand = api.hand_geometry(opening_m=0.07)
```

`geometry(entity, link=None, geom=None)` returns current `frame_pose_world`,
`bounds_local`, `bounds_world`, and a list of collision `geoms`. Bounds contain
`min`, `max`, `center`, and `size`. The frame pose describes the body origin, which
can be different from its geometric center. Each geom has its exact query ID,
owning entity/link, shape, pose, and bounds. Box `size_m` is full size. Mesh bounds
come from compiled vertices; curved primitives use conservative analytic boxes.
Use bounds to construct proposals, then preflight their actual collision shapes.

Geometry selection uses entity/link ownership. The lamp switch query therefore
includes `rocker_collision` even though its name does not contain “switch.” Static
shapes are cached; world transforms and bounds are evaluated at query time.

`hand_geometry` returns approach/closing axes, root-to-TCP calibration, hand geom
bounds in TCP coordinates, and conservative inner fingertip pad patches. The pad
calibration is specific to the installed Piper hand and validated against its
loaded tip meshes. It is not a generic gripper model.

## Preflight

```python
pose_check = api.check_pose(tcp_pose, opening_m=0.07)
grasp_check = api.check_grasp("rubik_cube", tcp_pose, opening_m=0.07)
path_check = api.check_path([pregrasp_pose, tcp_pose], opening_m=0.07)
```

`check_pose` evaluates the whole hand and any currently held free object. It
returns `feasible`, `reason`, collision/clearance `violations`, nearby geom pairs,
and `snapshot_id`. `opening_m=None` uses measured finger joint positions. Its
default clearance is 2 mm; positive-distance queries search within 20 mm and mark
the absence of nearer pairs as a clearance lower bound.

Preflight contact exemptions name individual finger/surface pairs:

```python
contacts = [
    {"robot_link": finger, "entity": "drawer_cabinet", "link": "upper",
     "geom": handle_geom_id, "max_penetration_m": 0.001}
    for finger in ("link7", "link8")
]
result = api.check_pose(tcp_pose, contacts=contacts)
```

Only the named finger contacts are exempted; a palm collision remains a violation.
Execution retains the existing `allowed_contacts=[entity]` interface and physical
contact checks. A preflight exemption does not alter execution permissions.

`check_grasp` sweeps each finger toward closure on copied state and locates its
first contact. It rejects missing contact, blocking geometry, incompatible contact
normals, and contact outside the calibrated pad band. Rays against actual target
surfaces test support across each pad patch so bounding-box overlap alone cannot
establish a grasp. The result includes predicted contact points, normals,
openings, and sampled pad support. The final check uses both fingers at their
predicted stopping positions, rather than forcing closed fingers through an object.

`check_path` samples intermediate SE(3) poses. Its default spatial resolution is
2 mm and accounts for angular displacement of the whole hand and held object.
It returns the first failing segment/pose or a successful sampled check. This
checks the current frozen scene: it does not predict a drawer or hinge moving
through physical contact, and it does not provide continuous collision certification.

All queries use copied simulation data and do not step the live simulator.
Ordinary infeasible results and per-query computation exhaustion are recoverable
query results; they do not consume motion primitives or latch an execution failure.
Invalid API arguments remain programming errors. Programs have a separate default
budget of 200 geometry queries, with 20 seconds and 4000 checked configurations
per preflight query. These times count toward the attempt's wall-time budget.

## Candidate generation

```python
result = api.grasp_candidates("rubik_cube", max_candidates=4)
if not result["candidates"]:
    # Inspect result["rejected"] and consider another measured approach direction.
    return
c = result["candidates"][0]
api.gripper.set_opening(c["opening_m"])
api.move_to(c["pregrasp_pose"])
api.run([api.tcp_pose(), c["tcp_pose"]], allowed_contacts=["rubik_cube"])
api.gripper.close(allowed_contacts=["rubik_cube"])
assert api.is_grasped("rubik_cube")
```

This illustrates grasp acquisition only, not a complete transfer task.

`grasp_candidates(entity, link=None, geom=None,
approach_direction_world=[0,0,-1], max_candidates=8, standoff_m=.12)` returns a
dictionary with `candidates`, rejection counts, status, and budget information.
It projects body/geom axes into the approach plane, samples bounded contact depths
and lateral offsets, checks jaw compatibility and closure, and checks the approach
path. Up to 36 proposals are examined until the requested candidate count or query
budget is reached. Feasible candidates found within that budget are ranked by pad
overlap and obstacle clearance. This is a deterministic bounded search, not an
exhaustive grasp planner. Select a specific geom for a handle; searching an entire
cabinet usually exceeds the hand opening.

Each candidate includes `tcp_pose`, `pregrasp_pose`, `approach_path`, `opening_m`,
`contact_rules`, `execution_allowed_contacts`, `grasp_check`, and `snapshot_id`.
The approach begins at the pregrasp pose, so first reach that pose with `move_to`.
Use the measured TCP as the first pose of the subsequent `run` call.

Checks and candidates describe the scene snapshot at query time. Requery after
objects or articulations move. Geometric feasibility does not establish frictional
retention, load capacity, or canonical task success; verify those during physical
execution. The helpers do not expose fixture-joint setters or object teleportation.

## Validation and evaluation

```bash
uv run python -m unittest tests.test_target_annotation_geometry \
  tests.test_target_annotation tests.test_target_annotation_evidence \
  tests.test_target_annotation_hand tests.test_target_annotation_model_recording -q

uv run python -m codesign.target_annotation.evaluate --workers 2 --replay
```

Regressions cover the cube's clear-but-empty grasp, the measured working grasp,
Piper pad placement, deterministic candidates, the actual lamp rocker, obstruction
between clear endpoints, carried-object collisions, query recovery/budgets, and
preservation of live state, targets, collision margins, and friction parameters.

### Separating a carried object from its support

A sampled path beginning at the current measured TCP may separate a carried
object from an existing support contact whose measured penetration is at most
1 mm. The signed distance must never decrease and must reach the requested
clearance before the path ends. Once clearance is reached, the pair receives
normal collision checks, so re-entry is rejected. This exception applies only
to measured carried-object support pairs; palm/finger contacts, new collisions,
and paths starting elsewhere keep their normal checks. Static pose checks do
not grant this departure allowance. Physics and canonical acceptance are unchanged.

### Preserving an existing carried grasp

Rigid-carry preflight preserves measured finger–object contact depths that exceed
the default 2 mm allowance but remain within the existing 6 mm execution limit.
The allowance is recorded per geometry pair from the live starting state; it does
not increase when a proposed configuration deepens the contact. This avoids
rejecting an otherwise unchanged, physically established grasp during transfer.
New contacts retain the usual limits. A regression checks both preserved carrying
and rejection of deeper finger closure.
