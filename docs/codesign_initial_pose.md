# Automatic initial poses

`submit` accepts robot YAML without `initial_pose_rad`. It first checks the normal
reset pose (including open grippers). Clear supplied or default poses are retained.

If robot contacts penetrate by more than the existing 1 mm tolerance, submission
tries up to 2048 deterministic joint configurations using the task seed. It mixes
local improvement with global samples inside joint limits, checking self,
workspace, and inter-robot contacts together. Passive and gripper joints retain
their reset positions; unlimited hinges are sampled within ±pi.

On success, the revision's hardware YAML receives `initial_pose_rad`. The mount
YAML receives per-instance overrides, allowing shared hardware to use different
poses. Both revised sources appear in the returned `design`. The simulator is
rebuilt from these files and checked again before replacing the live design.

If no clear pose is found, submission returns an error and preserves the live
design. Search exhaustion is not proof that a clear configuration cannot exist.
Collision-filtered pairs remain excluded, and this check does not certify a
collision-free trajectory or physical task success.

Self-collisions are also checked before constructing the simulator, using FCL
(the constructor's validator). A colliding supplied pose gets a bounded search
before construction and the recovered pose is saved as a per-instance mount
override. This avoids rejecting the design before scene recovery can run.
Scene-search solutions must pass FCL as well as MuJoCo before being saved.
Neither stage disables collision checks or guarantees success for arbitrary
geometry; fixed overlapping parts may require a hardware change.
