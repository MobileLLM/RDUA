# LIBERO-Pro shallow grasp diagnosis

The October 13, 2026 run `20261013T071510.423393Z-f39856c6-61fa-44a8-866d-25ca05212344`
in `.log/libero-pro/libero_spatial/0` reached pregrasp at step 69, executed the
remaining 40 mm approach by step 104, closed for six steps, and lifted by step
148. Tool call 7 reported a measured endpoint error of 0.896 mm. The video shows
the bowl remaining on the table. This run was subsequently interrupted; it is
not a completed benchmark failure report.

The approach was executed. The systematic error was the frame calibration:

| Contact geometry | Distance along hand +Z |
| --- | --- |
| GraspGenX Panda contact center | 103.4 mm |
| Robosuite Panda collision-pad center | 93.4 mm |
| Robosuite tool site | 97 mm |

The simulated pad center follows its authored body/geometry chain:
`52.4 + 56 - 15 = 93.4 mm`. Previously the adapter aligned hand roots, so the
physical pads stopped 10 mm behind the predicted contact center. For this
tilted grasp that is approximately 8.24 mm too high.

The adapter now derives the pad midpoint from the compiled model's authored
geometry and aligns it with the canonical contact center. The tool-from-grasp
translation becomes -107 mm rather than -97 mm along Z. Grasp targets therefore
advance 10 mm along their own approach axes, including tilted grasps. This is
an embodiment calibration, not an actor-specified downward offset. Preparation
uses authored transforms rather than live joint positions to keep caches stable.

## Validation

- A compiled-model regression checks that actual pad centers coincide with the
  predicted world contact for the logged tilted orientation at closed, half-open,
  and fully open jaw positions.
- A paired real LIBERO simulation diagnostic reused the logged pregrasp joint
  state and grasp orientation, six-step closure, and 70 mm lift. With the old
  target the bowl moved upward only 2.29 mm; advancing the target by the calibrated
  10 mm lifted it 80.86 mm. It remained 80.78 mm above its initial height after
  another three seconds holding the gripper closed.

The paired diagnostic initialized the arm at the logged pregrasp and used local
numerical IK and joint interpolation to isolate contact geometry. It did not
replay the exact service trajectory or rerun the actor, placement, or whole
benchmark. It establishes the shallow-contact defect for this grasp, not a
success-rate guarantee for all predicted candidates.

Run the calibration regression with:

```sh
.venv/bin/python -m unittest tests.test_libero_grasp_calibration -v
```

Start a fresh evaluation to pick up the corrected robot description and grasp
transform; an already running worker retains its previous calibration.

## Spatial task 1: prediction depth and incomplete closure

The later task 1 runs exposed two additional issues; neither was a skipped
pregrasp-to-grasp motion, and the -107mm calibration was present in the targets.

In `20261013T075031.021972Z-ce64453a-da68-4a88-8e98-8f8c79d5f6ee`, the actor
completed the 80mm approach with 0.622mm endpoint error. The chosen prediction's
pad center was at Z=0.963255m, while the observed bowl's upper bound was
Z=0.951965m. Its 0.797 model confidence did not establish physical contact.
A fresh segmentation of the same initial scene produced 524 points and no points
inside that candidate's closing region; original candidates 1, 2, and 4 had
10, 20, and 18 points respectively. This was newly reconstructed perception,
not a saved copy of the exact original point cloud.

Paired simulation diagnostics using the logged grasp and a 70mm lift, followed
by a three-second hold:

| Candidate / additional approach depth | Bowl height change after holding |
| --- | --- |
| Original candidate 0, no extra depth | approximately 0mm |
| Original candidate 0, 10mm | 65.0mm |
| Original candidate 0, 20mm | 81.6mm |
| Original candidate 0, 40mm | 69.6mm |
| Original candidate 1, no extra depth | 65.8mm |

These diagnostics initialized at the logged pregrasp and used local IK and joint
interpolation, as in the task 0 diagnostic. They show that candidate selection
can fix this miss without changing prediction poses, and that more depth is not
monotonically better. In the reconstructed cloud, a 40mm shift even removed all
closing-region support from original candidate 4, which had support unshifted.

In `20261013T074628.217007Z-f90c60f5-02fb-4793-8542-8b9952270812`, the actor
closed for five steps before lifting. An exact replay of recorded normalized
actions reproduced the miss. At lift start, the finger joints were at +24.67mm
and -25.70mm, still about 50mm apart in joint coordinates. Inserting 15 additional
closing steps (0.75 seconds) before replaying the same recorded lift reduced them
to +1.49mm and -2.59mm. The bowl then lifted and remained 83.3mm above its initial
height after a three-second hold. This comparison changed only the time allowed
for closure, not the grasp target. Joint separation is not a direct measurement
of the distance between pad surfaces.

The changes addressing these cases are:

- Rank learned candidates with observed closing-region support before those
  without it, preserving model order within each group and the original
  `prediction_index`. The region uses the calibrated jaw width and 10mm Y/Z half
  extents, with at least three observed points required. This is a coarse
  occupancy heuristic, not a guarantee of antipodal contact or collision freedom.
- Keep `approach_depth=0` by default and allow an explicit 0–40mm adjustment when
  geometry supports deeper insertion. Store adjusted poses consistently in the
  grasp reference so subsequent tools do not accidentally lose the depth.
- Expose measured finger positions, velocities, and limits as `gripper_state`
  in LIBERO observations, actor context, and joint-tool results. Tell the actor
  to complete necessary physical closure before lifting and verify object motion
  before attempting transport. The gripper's actuation semantics are unchanged.

The simulations isolate these two defects. Full actor-driven pick-and-place
success rates have not been evaluated after these changes.
