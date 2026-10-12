# Stapler into the middle drawer

Run the real VLM planner/actor and manipulation service:

```bash
uv run --locked python -m examples.experiments.put_stapler_to_middle_drawer \
    --no-viewer --exit-on-end --steps 2400 \
    --log-dir manipulation_tools/data/stapler_validation/my-run
```

Omit `--no-viewer` to use the browser dashboard. Model settings come from the root
`.env` (`OPENAI_MODEL`, `OPENAI_API_KEY`, optional `OPENAI_BASE_URL`). Start the
service using the instructions in [cube_stack_vlm](../../docs/cube_stack_vlm.md).
Use `--smoke --steps 3` for an offline simulator check.

This example uses workstation `layout01/style01` and the existing workstation
candidate 0012 robot/mount, copied here for reproducibility. SwarmAgent enables metric
depth by default on the existing `rear_upper` and `rear_lower` workspace cameras.
The example still enables depth at runtime for the authored `desk_side` (close desk view)
and `drawer_side` (below-desk oblique view) robot-mounted cameras because robot YAML
does not yet support the depth setting.
Selected cameras render aligned 800x600 RGB and metric depth. The example overrides
workspace image resolution and uses SwarmAgent's default elliptic contact cones with `impratio=10` to reduce
soft-contact slip. Task objects, friction coefficients, actuator force limits,
and success conditions are unchanged. The controller receives RGB-D, calibration, robot
joints and tool pose, with privileged observations disabled.

The `multiview` tool segments the same object from a single simulation observation,
transforms each cloud into world coordinates, and combines surfaces with voxel
averaging. Ambiguous detections need explicit per-camera selection. At least two
usable views are required. The fused `points_ref` works with existing learned
grasp generation, IK and trajectories. Fusion covers visible surfaces only.
`parallel_jaw` grasp proposals use measured cloud bounds and the registered finger
pad transform for thin handles; all motion still requires IK/planning and visual
verification.

Robot exports use a content hash and atomic publication under a process lock.
The warm service reuses robot preparation. Exact RGB/prompt segmentation results
use a bounded episode cache; depth projection always uses current calibration and
depth. Dynamic clouds and trajectories are never replayed across episodes.

Static collision registration includes authored root and fixed-descendant
geometry for all fixed fixtures, including the lamp and monitor, with a mounting
footprint exclusion on the desk. Intricate non-target primitive groups use
conservative bounds to stay within the service's 128-obstacle limit.
Moving drawers, held objects, and changing jaw geometry are not represented in
that static scene. The VLM must inspect views and choose safe approach waypoints.

Success is the simulator's `info["success"]`, recorded in `report.json`, separately
from the VLM's completion claim. Events and camera snapshots preserve failed
attempts as well as successful runs. See `ITERATIONS.md` for validation evidence.

See [Gripper physics investigation](GRIPPER_PHYSICS.md) for the normalized
command-to-force mapping and controlled contact-solver comparisons. The example now uses the tested elliptic cone and `impratio=10` setting; other
diagnostic variants remain separate.
