# Observation-only door baseline

Suite: `door_manipulation`. Layout: `layout01`. Style: `style01`.
Mode: `workspace-level`; the user-supplied robot and mount are shared unchanged.

Each `tasks/<task_id>/` directory contains its own standalone controller with a
task-ID check, as required by the evaluator.
Controllers import only NumPy, the standard library, and the public BaseController
API. The observed target distinguishes fully open, fully closed, and halfway.

The policy solves the planar two-link mechanism analytically from static geometry
and advances its reference toward the observed target at 0.15 radians/second.
Two 0.344 m links and the wrist circle coefficients come from the supplied robot
and mount and the public style01 asset geometry. The door's full-open limit is
1.570796327 radians. Physical joint targets are normalized using public action
metadata supplied by the harness, not environment methods.

The former controller changed simulator joint poses during reset. This policy
cannot do that. The supplied robot has a zero initial pose, so the secondary
attachment may cause a large initial constraint transient. Evaluation must expose
that behavior; task success alone does not establish valid initialization.
