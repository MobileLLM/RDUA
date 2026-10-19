# Piper workstation

This example mounts the native six-axis Piper arm and its parallel gripper on
the workstation desktop. `robot.yaml` uses BYORobotSim's imported embodiment
format, rather than the modular robot schema. It references the Piper URDF,
SRDF, and meshes installed under the repository's BYORobotSim embodiment assets.
If assets are installed elsewhere, adjust the two paths in `robot.yaml`.

Run from the repository root (model credentials and `OPENAI_MODEL` can come
from `.env`, or supply `--model`):

```sh
uv run python -m evaluation \
    --eval-config examples/workstation_piper/throw_bottle.yaml \
    --no-viewer
```

The evaluation uses layout01/style01, seed 0, workspace cameras, and a 1000-step
budget. Logs and camera recordings are written under
`.log/byorobotsim/workstation_assistant/throw_bottle_to_trash/`.

Automatic manipulation uses the `manipulation` calibration in `robot.yaml` and
requires the manipulation service (default port 18765). Add `--joint-tools-only`
to run without the service. Both modes expose the native logical gripper action,
measured finger state, and tool pose.

The original evaluation stopped at step zero because gripper controls and tool
feedback were missing. The controller integration now addresses those issues;
task success still depends on grasping, reachability, planning and execution.
See [embodiment integration](../../docs/embodiment_integration.md) for the generic
configuration contract and learned-gripper asset requirements.
