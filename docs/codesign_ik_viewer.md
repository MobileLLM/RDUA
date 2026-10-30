# Interactive robot IK viewer

Install the visualization dependencies from the repository root:

```bash
uv sync --extra visualization
uv run python codesign/examples/ik_viewer.py
```

Open `http://127.0.0.1:8080`. The default robot is
`codesign/examples/6_dof/robot.yaml`. Drag the target's arrows or planes to
translate the grasp center, and its rings to rotate it. The smaller coordinate
frame shows the actual grasp center. The sidebar reports residual errors and
provides **Reset home** and **Track orientation** controls.

To load the 3-DOF example:

```bash
uv run python codesign/examples/ik_viewer.py --robot codesign/examples/3_dof/robot.yaml
```

`--mode auto` (default) tracks position for chains with fewer than six joints
and full pose otherwise. Use `--mode position` or `--mode pose` to override.
The 3-DOF arm cannot independently satisfy arbitrary position and orientation.
For robots with multiple grippers, select one using `--end-effector MODULE_ID`.
Only that gripper's ancestor arm joints participate in IK. Finger joints stay
open. The supported gripper is `piper_hand`; its grasp center is 0.13 m along
the asset root's local +Z, matching the codesign reachability tools.

Use `--port 8081` to choose another port. For a remote machine, forward the
chosen port over SSH, or bind to an accessible interface using `--host`.

The viewer uses MuJoCo forward kinematics and Jacobians with warm-started,
damped least-squares IK, joint limits, bounded updates and descent checks.
Visual geometry is uploaded once and its poses update at approximately 30 Hz.
The base stays fixed at its initial pose. This is a kinematic preview, without
physics stepping, collision avoidance or trajectory planning. Unreachable
targets retain residual error; a local solver can also stall near singularities.
Use smaller target motions or reset home if needed. All connected browsers share
one target and robot state. Stop the server with Ctrl+C.
