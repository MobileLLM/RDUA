# Door baseline evaluation review

Latest evaluation: [feedback](eval/feedback.md).

Configuration: door_manipulation, layout01, style01, workspace-level; seeds
0, 1, 2; at most 600 steps; 0.05-second control interval and 0.00005-second
physics interval. Robot and mount are the supplied originals.

| Task | Successful episodes | Steps per seed | Final door opening | Target |
| --- | --- | --- | --- | --- |
| open_door | 3/3 | 376 | 98.0118% | 100% |
| close_door | 3/3 | 42 | 1.8397% | 0% |
| open_door_halfway | 3/3 | 188 | 48.1812% | 50% |

All three seeds produced identical trajectories for each task in this fixed
configuration. These are nine scheduled episodes, not evidence of nine distinct
initial conditions. The simulator reports success within 2 percentage points of
the target; it does not require an exact target or a sustained hold afterward.

Suite success rate: 1.0. Error count: 0. Module cost: 14.0. Shared design cost:
14.0. Mean effort_efficiency: 0.2726336989340768 (upstream metric).

## What was verified

- All candidate artifact hashes match the evaluated files.
- Every trace has one reset record plus the reported number of control steps.
- Every action has the declared robot IDs, shape, finite values, and bounds.
- Episode success flags and effort metrics match terminal simulator info.
- All terminal door percentages satisfy the reported success tolerance.
- Twenty-four automated tests passed, including action normalization, nonzero-pose
  holding, observation-only task policies, layout validation, error aggregation,
  and worker timeout handling.
- Real simulator smoke tests passed for task-level and workspace-level layouts,
  including classification of controller faults and incompatible mounts.

## Physical initialization limitation

The robot resets with all three joints at zero while the secondary mount connects
it to the door. That pose is inconsistent with the planar attachment geometry.
The original controller changed runtime joint poses during reset; this controller
has no environment access and cannot perform that correction.

The first 0.05-second step sends the observed door opening from 0% to -16.61% for
the opening tasks, and from 100% to -52.54% for closing. The mechanism subsequently
settles and the controller reaches the success tolerance. Closing benefits from
this large initial transient, so its speed is not a clean measure of policy skill.

The harness action conversion and result reporting are consistent with the pinned
simulator. These results do not establish physically sound reset behavior. A
separate simulator/harness initialization change should establish a feasible
closed-chain pose for each task's initial door state, without granting controllers
runtime access or silently changing success criteria. No such change was made in
this run.

## Observation videos

The latest evaluation includes nine verified H.264 MP4 files: one workspace camera
for each of three tasks and three seeds. Each video is 1600 x 1200 at 20 FPS and
contains the reset frame plus every control step. Frame counts, terminal frames,
and trace frame references were checked against the episode reports. Rendering
preserved the previous success, step counts, and aggregate metrics.

Seed 0 videos: [open](eval/open_door/seed_0/videos/workspace_camera.mp4),
[close](eval/close_door/seed_0/videos/workspace_camera.mp4), and
[halfway](eval/open_door_halfway/seed_0/videos/workspace_camera.mp4).
