# Gripper action and contact-physics investigation

The normalized action controls jaw **position**, not force. Actual squeeze during
the tested grasp is about **1.65 N per jaw**, despite a 5 N limit.

The evidence identifies **soft-contact slip as a major contributor**. The same
grasp slipped under the default settings even while stationary. With unchanged
force, friction, hardware and recorded actions, either elliptic cones plus
`impratio=10` or `noslip_iterations=10` retained the stapler through the carry
and a further 30-second hold. Elliptic cones alone only delayed the loss.
These are mechanism diagnostics, not full drawer-task success.

![Measured jaw aperture and actuator force](GRIPPER_PHYSICS.png)

## Command-to-force path

1. `RobotGymnasiumEnv.action_to_targets` maps action `a` to closure fraction
   `g = (a + 1) / 2`.
2. `GripperControl.targets` interpolates the profile's physical jaw targets.
   For Gloria M: left jaw `q_target = -0.05 g` metres, right jaw
   `q_target = +0.05 g` metres.
3. `env.step` holds those targets for 0.05 seconds, with 200 physics steps at
   0.00025 seconds each.
4. `MujocoRuntime._apply_torque_control` configures native PD actuators on every
   physics step. Each jaw applies approximately
   `F = clip(100 * (q_target - q) - 5 * q_velocity, -5, +5)` newtons.
   The force sign differs between the mirrored jaws. Joint damping and contact
   dynamics also affect the actual contact normal force.

| Action | Closure fraction | Nominal target aperture |
| --- | --- | --- |
| -1 | 0 | 100 mm |
| 0 | 0.5 | 50 mm |
| +0.2 | 0.6 | 40 mm |
| +1 | 1 | 0 mm |

These are nominal aperture values from 50 mm travel per jaw; pad calibration has
small geometric offsets. An object stops the jaws before they reach the requested
position. At rest, a 30 mm aperture therefore leaves about 15 mm position error
per jaw and generates about **1.5 N per jaw**, even at action +1. The 5 N profile
limit is a ceiling, not the force requested by +1. Increasing the ceiling alone
would not increase a 1.5 N PD command.

The VLM's joint-feedback compensation applies to arm joint actions, not the
logical `hand` action. `_hold` preserves the previous gripper command during
trajectories; the diagnostic recorded the fully closed targets throughout.

Source locations in the installed simulator checkout:

- `/data/jxg/SwarmAgent/byorobotsim/sim/gym/base.py`: `action_to_targets`, `step`.
- `/data/jxg/SwarmAgent/byorobotsim/sim/core/robot.py`: `GripperControl.targets`.
- `/data/jxg/SwarmAgent/byorobotsim/sim/engines/mujoco/runtime.py`: `_apply_torque_control`.
- `/data/jxg/SwarmAgent/byorobotsim/embodiments/grippers/gloria_m/manifest.json`: gains, force limits and jaw targets.

## Measured evidence

A deterministic diagnostic uses the same VLMController execution layer and
camera-derived fused stapler cloud. It closes, lifts 20 cm, carries forward
50 cm, then sideways 30 cm. It records commands and low-level telemetry separately;
no simulator contact data or object pose is passed to the actor or tools.

At step 208, after lifting:

- Jaw positions: approximately -0.0334 m and +0.0335 m.
- Targets: -0.05 m and +0.05 m.
- Applied actuator forces: -1.656 N and +1.649 N.
- Both fingers have load-bearing contacts with the stapler.
- The grasped body's compiled mass is 0.06 kg (weight approximately 0.59 N).
- Jaw sliding friction is 1.0. Contacts use dimension 3: normal and sliding
  friction, without explicit torsional/rolling friction.
- Default solver: Newton, 100 iterations, pyramidal friction cone.

The static scalar friction budget exceeds the object's weight, but that alone
does not establish rotational stability or account for contact compliance.

## Controlled replays

All carry replays use the same recorded action sequence and seed 0. Experimental
physics changes begin around the end of the initial lift, at step 208; no new
perception, grasp proposal, or planner decisions are introduced. The stationary
variant instead repeats the final lift action. Samples are at control boundaries
(20 Hz), so loss times are the first sampled absence of jaw contacts, not exact
substep times.

| Diagnostic variant | First sampled contact loss | End of 535-step replay |
| --- | --- | --- |
| Original physics | Step 463 / 23.15 s | Dropped |
| Sliding friction 1 → 3 | Step 264 / 13.20 s | Dropped |
| Jaw stiffness 100 → 500 N/m; same 5 N cap | Step 519 / 25.95 s | Dropped |
| Explicit torsional friction (`condim=4`) | Step 364 / 18.20 s | Dropped |
| Stronger stiffness plus torsional friction | Step 421 / 21.05 s | Dropped |
| Original physics, stationary after lift | Step 485 / 24.25 s | Dropped |
| Elliptic cone; original gains, limits and friction | No loss | Retained, with approximately 1.64 N per jaw |

The higher-stiffness variants activate on step 208; other physics interventions
activate on step 209. All share the same pre-intervention pickup. This one-control-
interval boundary difference is retained in the raw scripts and is a limitation
of comparisons between those variants.

The stationary failure shows that carry acceleration is not required to trigger
loss. Raising sliding friction or squeeze alone was insufficient in these trials.

Extended checks ran to step 1135 (56.75 simulated seconds), including 30 seconds
of stationary holding after the same carry:

| Extended variant | First sampled contact loss | Final result |
| --- | --- | --- |
| Elliptic cone alone | Step 637 / 31.85 s | Dropped |
| Elliptic cone plus `impratio=10` | None | Retained; 1.654 / 1.648 N per jaw |
| Original pyramidal cone plus `noslip_iterations=10` | None | Retained; 1.660 / 1.652 N per jaw |

The successful variants exactly match baseline jaw positions before intervention
(maximum difference 0 over the first 208 control steps). Rendering was omitted
during those replays to make the diagnostics faster; final camera frames confirm
retention. Contact telemetry was never passed to the controller.

MuJoCo's documentation explains that `impratio` increases frictional relative to
normal constraint impedance with elliptic cones, reducing slow slip without
increasing the friction coefficient or guaranteeing sticking. NoSlip is a
post-processing solver specifically intended to suppress drift from soft contact
constraints. This matches the observed failure and controlled comparisons. It
is not evidence that the normalized action mapping is broken, nor proof that
any grasp will be reliable under these settings.

For the next full-task trial, prefer an **explicitly recorded** elliptic cone plus
`impratio=10` setting. It retained this grasp without raising friction, actuator
limits, or stiffness. Retest the complete task: the diagnostic establishes
retention along one path, not drawer placement/closure or cross-seed reliability.

Documentation: [impratio](https://mujoco.readthedocs.io/en/stable/XMLreference.html#option-impratio)
and [NoSlip iterations](https://mujoco.readthedocs.io/en/stable/XMLreference.html#option-noslip-iterations).
Installed version: MuJoCo 3.13.0. Documentation was checked against the official
[XML reference source](https://github.com/google-deepmind/mujoco/blob/main/doc/XMLreference.rst).

These are single-seed mechanism diagnostics, not a reliability estimate or a
completed drawer task. The subsequent user-authorized attempt 08 applies elliptic cones with impratio=10
to the example; the other diagnostic modifications remain isolated. The next
full-task experiment should explicitly identify any solver change, rather than
attribute its outcome solely to a controller improvement.

## Reproduction artifacts

Artifacts are under `manipulation_tools/data/stapler_validation/`:

- `diagnose_grip_physics.py`: observed pickup, baseline telemetry, and command replays.
- `replay_grip_physics.py`: stationary, elliptic and combined comparisons.
- `replay_grip_extended.py`: extended elliptic retention check.
- `replay_grip_softcontact.py`: extended impedance and NoSlip comparisons.
- `grip_physics/actions.json`: exact baseline action sequence.
- `grip_physics/*.json`: jaw targets, positions, velocities, actuator forces and
  per-contact forces/friction for each control interval.
- `grip_physics/*-rear_upper.png`: final camera evidence for replay variants.
- `force_baseline_probe/`: tool events and camera snapshots for the baseline.

Run diagnostic scripts from the repository root with
`uv run --locked python -c "exec(open('SCRIPT_PATH').read())"`.
The first script requires the manipulation service; replay scripts use the saved
actions and simulator only. Existing artifact filenames must be preserved when
running additional trials; choose new output directories before rerunning.
