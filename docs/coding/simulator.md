# Coding sandbox and simulator API

[中文说明](simulator-zh.md)

The shared `codesign.coding.sandbox.Sandbox` class provides Linux Bubblewrap isolation
for both modular robots and Franka. One host `SimulationService` applies the selected
hardware policy to all trials in a run.
The public SDK contains controller/planner code, document validation, schemas,
selected inputs, and a socket client. Task implementations, the simulation
engine, and evaluators stay on the host. The local MuJoCo planner compiles an
independent model from the geometry returned at reset.

Run commands below from the main repository root using `uv`. Linux, Bubblewrap,
working user namespaces, and the project's installed dependencies are required.
Unavailable isolation fails explicitly. The Python API trial checks below need
no model or authentication. The normal CLI now launches a real Codex session;
see [authentication and session supervision](session.md).

## Check the normal entry point

Omit `--output` to select a fresh timestamped path automatically:

```bash
uv run python -m codesign.coding --help
uv run python -m codesign.coding \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model YOUR_MODEL_ID
```

The default is `.log/codesign/coding/{suite}/{LxxSxx}/{timestamp}` under the
repository root; `layout01` and `style01` map to `L01S01`. Timestamps use
Asia/Shanghai time with microseconds and the `+0800` offset. An explicit
`--output runs/coding/manual-step45-cli` overrides this default; use a fresh
path for every run. Argument parsing does not create directories.

Each run contains `sandbox/`, `result/` and `config.json` at the top level.
`config.json` records all resolved run settings, including defaults and paths,
without credential contents or environment values. Exported
inputs, agent work, private logs, credentials, and sockets live under
`sandbox/`. `result/` is reserved for frozen hardware/controllers, final videos,
`results.log`, and `report.json`; see the [complete workflow](README.md).

Help exits 0. The invocation prepares the exported filesystem, prints
`Sandbox isolation verified`, inherits host authentication and runs one
supervised Codex session with both services. After teardown it automatically
freezes, scores and records the submitted design. Exit 0 means all final
episodes and videos completed; invalid submissions or execution errors exit 1.
Service sockets are removed on exit. Add `--robot-kind franka` to
select the fixed Panda workflow, or `--robot-kind adaptive-franka` for an
[adaptive Franka base placement](adaptive_franka.md); omission selects `modular`. The host selects
the policy before accepting candidates.

With `--input-type rgbd`, the public socket uses a sensor-only contract. Context
contains no `planning` field; observations contain robot proprioception and
`rgbd[camera_id]` frames with RGB, float32 metric depth, validity masks,
intrinsics and `camera_to_world`. Use `sim.observe()` for the current sensor state
and `sim.render_rgbd(camera)` for one camera capture. These operations are
available only in RGB-D mode. Ground-truth mode retains the planning context and
RGB-only `render()` behavior documented below.

## Run a real isolated trial without a model

The example hardware in [examples/robot_1.yaml](examples/robot_1.yaml) and
[examples/mount.yaml](examples/mount.yaml) is a small service demonstration.
The Franka examples are [franka_robot.yaml](examples/franka_robot.yaml) and
[franka_mount.yaml](examples/franka_mount.yaml). These are service checks, not
solutions to the door task.

The following command prepares a fresh run, starts the host service, and invokes
only the public client inside Bubblewrap for both hardware kinds. It also checks terminal feedback,
early close, the shared reset budget, and socket teardown.

```bash
uv run python - <<'PY'
from pathlib import Path
import shutil
import json

from codesign.coding.sandbox import Sandbox
from codesign.coding.config import RunConfig, default_output
from codesign.coding.task_suite import TaskSuite
from codesign.coding.services.simulation import SimulationService

client = r'''
import json
from pathlib import Path
import numpy as np
from PIL import Image
from byorobotsim.controller.backends.mujoco import MujocoPlanner
from simulator import Simulator

with Simulator() as sim:
    obs = sim.reset("open_door")
    assert sim.context["episode_seed"] == 7
    planner = MujocoPlanner(sim.context)
    print("Planner bodies:", planner.model.nbody)
    image = sim.render()
    print("RGB:", image.shape, image.dtype)
    Image.fromarray(image).save("/work/frame.png")
    action = {
        key: np.zeros(len(spec["ids"]), dtype=spec["dtype"])
        for key, spec in sim.context["actions"].items()
    }
    try:
        sim.step({})
    except RuntimeError as exc:
        assert str(exc) == "invalid_action"
        print("Invalid action rejected")
    else:
        raise AssertionError("Invalid action was accepted")
    while not sim.done:
        reply = sim.step(action)
        print("Step:", reply["diagnostics"]["time_sec"], "done:", reply["done"])
        if not reply["done"]:
            assert "result" not in reply
    result = sim.last_result
    assert result["steps"] == 3 and result["stop_reason"] == "truncated"
    assert {"reward", "success", "failure", "metrics"} <= result.keys()
    try:
        sim.step(action)
    except RuntimeError as exc:
        assert str(exc) == "episode_finished"
    else:
        raise AssertionError("Finished episode accepted another step")
    assert sim.close() == result and sim.close() == result
    Path("/work/result.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))

with Simulator() as sim:
    sim.reset("open_door")
    assert sim.context["episode_seed"] == 11
    partial = sim.close()
    assert partial["stop_reason"] == "closed_early" and not partial["completed"]
    print("Early close:", partial["stop_reason"])

with Simulator() as sim:
    try:
        sim.reset("open_door")
    except RuntimeError as exc:
        assert str(exc) == "trial_budget_exhausted"
        print("Shared trial budget exhausted")
    else:
        raise AssertionError("Trial budget was bypassed")
'''

for robot_kind in ("modular", "franka"):
    config = RunConfig(
        suite="suite01-easy-1", layout="layout01", style="style01",
        model="unused", output=default_output("suite01-easy-1", "layout01", "style01"),
        robot_kind=robot_kind, episode_seconds=0.06, max_trials=2, trial_seeds=(7, 11),
    )
    with Sandbox(config.sandbox_dir) as sandbox:
        suite = TaskSuite(config, sandbox)
        examples = ({"robot_1.yaml": "robot_1.yaml", "mount.yaml": "mount.yaml"}
                    if robot_kind == "modular" else
                    {"franka_robot.yaml": "robot.yaml", "franka_mount.yaml": "mount.yaml"})
        for source, target in examples.items():
            shutil.copy2(Path("docs/coding/examples") / source, sandbox.work / "design" / target)
        sandbox.verify(
            imports=("simulator", "byorobotsim.controller.backends.mujoco"),
            forbidden_imports=("byorobotsim.envs", "byorobotsim.sim.engines"),
            hidden_paths=(Path.cwd(),),
        )
        with SimulationService(config, sandbox, suite) as service:
            sandbox.expose_socket(service.path)
            sandbox.run(["/opt/venv/bin/python", "-c", client], timeout=90)
        result = json.loads((sandbox.work / "result.json").read_text())
        if robot_kind == "franka":
            assert "module_cost" not in result["metrics"]
        assert not service.path.exists()
        print("Hardware:", robot_kind, "service socket removed:", service.path)
        print("Artifacts:", sandbox.work / "frame.png", sandbox.work / "result.json")
PY
```

Expected: exit 0 for both hardware kinds; runtime isolation passes; modular
planning has 18 bodies and Franka planning has 24; both RGB images are `(512, 512, 3) uint8`. The three
step times are `0.02`, `0.04`, and `0.06`. The final result contains measured
reward, success/failure, evaluator metrics, and `stop_reason: truncated`.
The modular door example returns reward `0.0`, success/failure `false`, and
`door_error_percent: 100.0`. The next trial uses seed 11 and closes early;
another reset is rejected. Each run prints its fresh output path and removes
its socket. Inspect `sandbox/work/frame.png`, `sandbox/work/result.json`, and
`sandbox/private/trials/` under the printed path. `result/` remains empty.

## Public Python API

| Operation | Behavior |
| --- | --- |
| `Simulator()` | Connect to `/run/codesign/simulator.sock` inside the sandbox. The host API can supply an explicit socket path. |
| `reset(task, design="/work/design")` | Send `robot_*.yaml` (modular) or `robot.yaml` (Franka), plus `mount.yaml`, return the initial observation, and populate `context`, `done`, and `last_result`. Controller Python stays in the sandbox. |
| `context` | Task ID, control timing, joint/action metadata, cycling episode seed, authored cameras, and portable planning geometry. |
| `step(action)` | Advance one 0.02-second interval. Return `observation`, `diagnostics`, `done`, and `horizon_reached`. Add `result` only when finished. |
| `render(camera=None)` | Return an RGB numpy array from the main camera or a named authored camera. Does not advance physics. |
| `close()` | Finalize a partial episode or return the cached terminal result, then release the connection and temporary planner assets. Repeated calls return the same result. |
| `previous_result` | Result of the preceding episode when reset on the same connection finalizes or replaces it. |

Construct a task's local controller from `sim.context` and call
`sim.step(controller.control(obs))` until `sim.done`. See the
[modular deployment skill](../../codesign/coding/.skills/deploy-modular/SKILL.md) for the controller loop. Reset can finish
immediately if the initial task state already succeeds or fails.

The terminal `result` includes `task`, `trial`, `seed`, cumulative `reward`,
`success`, `failure`, evaluator `metrics`, `steps`, `simulated_seconds`,
`peak_joint_effort`, `terminated`, `truncated`, `stop_reason`, and `completed`.
Metrics preserve the benchmark's final info beyond ordinary physical metadata.
Normal completion reasons are `success`, `reset_success`, `failure`,
`terminated`, and `truncated`. Early reset/close, disconnect, shutdown, and errors
have explicit reasons and `completed: false`. Unavailable measurements are null.

Every accepted reset request consumes one run-wide trial, including invalid
hardware or task selection. Seeds cycle across all tasks and connections.
Malformed requests are rejected before reset accounting. Budget exhaustion
leaves any existing episode intact. The host-selected hardware policy requires:

- `modular`: schema 6.0, 1–8 contiguous `robot_*.yaml` files, at most eight
  mounted instances, and the suite's required tool profile. Mount orientation
  comes from the workspace frame; `mount_yaw` is rejected, including zero.
- `franka`: one schema 7.0 `robot.yaml` with exactly
  `source: {embodiment: franka-panda}`, one replacement of `panda_hand_joint`
  using the required tool, and one to eight mounted instances sharing hardware
  key `robot`. Each instance has exactly one primary mount using
  `robot_frame: base`, and may set its own `initial_pose_rad` and `mount_yaw`.
  Arbitrary URDFs, other embodiments, altered arm hardware, and mixed candidate
  filenames are rejected. Mount/reset choices and valid tool attachments remain
  configurable. The sandbox includes only the selected Franka reference assets.
  The `base_structure` key is forbidden, including empty values.
- `adaptive-franka`: the same installed Franka and required tool, with an optional
  arm-only `base_structure` to improve reachability by repositioning the base.
  Without a support, each instance mounts directly through `robot_frame: base`.
  With a support, each instance mounts through an unused root-module frame
  named `base_structure/<root_module>:<face>`. The structure has at most
  256 modules and 100 size units per axis. Both trial resets and final submission
  freezing enforce these restrictions. See [the format and examples](adaptive_franka.md).

`mount_yaw` is an optional angle in radians on an imported robot's mount binding,
defaulting to zero. It rotates the base about the selected mount's local +Z
(outward surface normal), preserving the contact position and normal, including
on walls, ceilings, and tilted supports. It is available to non-modular imported
embodiments in byorobotsim; the coding service selects Franka only. See
[two_frankas_mount.yaml](examples/two_frankas_mount.yaml) for two Frankas sharing
`robot.yaml` with independent base rotations. Send an action for every instance
ID in `robots`; inspect the returned context for scoped joint and body IDs.

Every YAML document is bounded to 256000 bytes. The client sends all discovered
candidate robot files, so mixing the two formats is rejected by the host.
The selected policy cannot be changed through a simulator request. Franka
result metrics omit module cost; mobile-Franka metrics include support-module
cost only. See the
[sandbox Franka skill](../../codesign/coding/.skills/deploy-franka/SKILL.md) for the fixed-arm controller workflow.

Actions must match all robot keys, array shapes, and finite action-space bounds.
Unknown tasks/cameras/operations and extra request fields are rejected. JSON
messages are finite and bounded to 64 MiB; numpy values use numeric envelopes.
Errors expose a short code; host tracebacks are written only under `sandbox/private/`.

## Filesystem and lifecycle

Bubblewrap exposes the public kit read-only at `/opt/codesign`, the Python
runtime/dependencies read-only at `/opt/venv`, `/work`, minimal system paths,
fresh temporary storage, and the single explicitly mounted simulator socket.
It clears inherited credentials/proxies, hides the repository and host home,
and disables direct networking. `Sandbox(root, writable_work=False)` uses a
read-only work mount. `sandbox.expose_socket(service.path)` exposes the simulator;
without this call no endpoint is visible. `mount(source, target, writable=False)`
adds an explicit file/directory mount; mounts cannot overlap standard mounts or
change while owned processes are running. The sandbox is independent of robot
schemas and benchmark configuration. `TaskSuite(config, sandbox)` owns
suite selection, exported SDK/assets, and hardware-specific instructions.

Use `sandbox.run(command, timeout=...)` for bounded commands or
`sandbox.popen(command, ...)` for an owned background process. Context exit
stops remaining owned processes; normal completion, timeout, and interruption
also clean up commands launched with `run()`. Work and diagnostics are retained.
The [session launcher](session.md) uses this ownership to supervise Codex.

The host owns `sandbox/private/trials/<number>/`: validated candidate YAML, the reset
request, actions in `actions.jsonl`, and measured `result.json`. Detailed errors
go to `sandbox/private/trial-service-errors.log`. `SimulationService` closes active
connections, releases native environments on their owning threads, joins the
handlers, and removes its socket when its context exits. This also applies on
an exception or Python interruption. Whole-agent process supervision is implemented in step 7.
The host socket path is `sandbox/sockets/simulator.sock`; its sandbox-visible
path stays `/run/codesign/simulator.sock`. The sandbox-visible public and work
paths also stay `/opt/codesign` and `/work`.

The normal CLI includes authentication/inference access (step 6) and one
supervised agent session (step 7). Submission freezing and final scoring
(steps 8–10) remain unimplemented.
