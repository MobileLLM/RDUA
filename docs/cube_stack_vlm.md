# Cube stack with VLMController and the live dashboard

The installed submodule `benchmark/byorobotsim` (`byorobotsim`) provides
`task_class("cube_stack")`, a real Gymnasium environment backed by MuJoCo.
Its instruction is **Stack the red cube on top of the green cube.** The task
ships with a default modular arm/gripper setup and the `table_overview` camera.
Task success requires the released red cube to settle on the green cube.

## Run

From the repository root:

Add your connection settings to the repository-root `.env`:

```dotenv
OPENAI_API_KEY=your-key
OPENAI_BASE_URL=https://api.openai.com/v1
OPENAI_MODEL=YOUR_VISION_MODEL
```

The example loads this file before creating either model client. Existing shell
environment variables take precedence. `OPENAI_BASE_URL` is optional; set it to
your provider's endpoint when using an OpenAI-compatible service. You can also
select the model with `--model`.

```bash
uv sync --locked
```

Start the manipulation service in a separate terminal (after the one-time
[backend and Gloria setup](manipulation_tools.md) and
[SAM3 setup](../manipulation_tools/README.md#sam3-text-prompted-image-segmentation)):

```bash
uv run --project manipulation_tools --extra server --extra gpu --extra sam3 --locked \
    manipulation-server --config manipulation_tools/configs/demo.yaml
```

Then run the controller; no manipulation JSON is needed:

```bash
uv run --locked python -m examples.experiments.cube_stack_vlm
```

Open **http://127.0.0.1:8080**. The viewer starts before environment construction;
the first images appear after reset. Planner and actor run synchronously while
the local HTTP server serves its JavaScript UI separately. Simulation time does not
advance while waiting for a model response. Each real `env.step` produces a new
camera update, even during a multistep tool execution.

The desktop layout dedicates 60% of the width to conversation and tool history,
and 40% to the current camera, subgoals, and feedback. Narrow screens stack the
panels. The page polls every 350 ms, reconnects automatically, and preserves
expanded event details. Disable **Follow live** to read earlier events. Use the
camera selector to switch views. The active subgoal is highlighted in green.

The dashboard shows:

- Instruction, controller status, simulation step budget, plan revision, and
  zero-based current subgoal index. Index equal to plan length means complete.
- Ordered subgoals with current/pending/finished labels and success criteria.
- Current RGB images labeled by camera and observation step.
- Readable request summaries, planned subgoals, tool arguments, candidate tables,
  outputs, errors, validation feedback, and interruptions. Full request JSON and
  raw responses remain available under each card's collapsed details.
- SAM3 overlays with detection IDs and confidence, plus grasp candidate previews
  showing the point cloud and native grasp axes in XY/XZ/YZ views. Candidate IDs
  match the tool result; these are pose previews, not rendered gripper geometry.
- Authoritative environment outcome, separately from the actor's completion claim.

The latest 200 conversation/events are retained in the UI. Routine environment
steps update the camera/outcome without flooding the timeline. Preview images are
served separately and retained with their history event, so later frames do not
overwrite earlier results. The actor receives up to six recent derived tool images
from its current subgoal, labeled by call ID and tool-call step; numeric outputs
and references stay in JSON history. Model image transport still uses encoded
images, but image bytes are not repeated in viewer JSON. The viewer stays open after completion or
a rollout error until Ctrl+C. `--exit-on-end` closes it automatically.

To check the actual simulator and viewer without credentials or API requests:

```bash
uv run --locked python -m examples.experiments.cube_stack_vlm \
    --smoke --steps 3
```

Smoke mode uses deterministic planner/actor implementations inside the real
`VLMController`, issuing hold commands until the budget expires. It does not
attempt stacking. Add `--exit-on-end` for an automated smoke check.

To exercise the actual manipulation service without model credentials:

```bash
uv run --locked python -m examples.experiments.cube_stack_vlm --tool-check
```

This runs `perceive` on the red and green cubes, passes its cloud to `grasp`, checks the candidates
with `ik`, and calls `trajectory` with `execute: false`. It displays the resulting
previews and fails explicitly on missing/ambiguous geometry or service errors.
It checks tool integration; it neither executes the planned motion nor stacks cubes.
It requires the same running service and prepared robot/gripper assets as normal mode.

The actor omits fixed subgoal start images by default. Add
`--actor-send-subgoal-start-images` to include them alongside current images
and tool previews.

Other options: `--model`, `--actor-model`, `--steps`, `--seed`, `--host`, `--port`,
`--robot`, `--mount`, `--no-viewer`, and repeated `--camera` flags. For example,
`--camera table_overview --camera wrist_camera` sends both views to the model
and dashboard. Custom robot/mount configurations must support the selected
camera IDs. In the default initial pose the wrist view is largely occluded;
the overview camera shows both cubes. For a remote machine, forward port 8080
over SSH. The default bind
address is localhost. Headless rendering defaults to `MUJOCO_GL=egl`; set
`MUJOCO_GL` yourself to select another supported rendering backend.

## Motion tools

Normal runs automatically register `perceive`, `grasp`, `ik`, and
`trajectory`, plus
`inspect_joints` and `command_joints`. Joint commands apply
bounded relative physical joint changes (at most 0.15 per joint) for 1–10 control
steps, using the environment's normalized absolute action space. Gripper commands
are -1 for open and +1 for closed. Unspecified physical joints hold their measured
positions at tool start; gripper commands persist between tools. Completion
reports fresh measurements after the last action, without claiming the robot
reached its targets or completed the task.

Automatic setup exports the resolved robot to URDF/meshes, registers its six
physical arm joints with the Gloria jaws locked at their authored initial positions,
waits for preparation, and enables the manipulation tools.
It derives the base pose and native gripper transform from the simulator and
prepared Gloria assets. The default `table_overview` RGB-D camera supplies aligned
depth, intrinsics, and optical camera poses; calibration is refreshed every step,
including for moving cameras. RGB-only cameras can segment but cannot supply
`points_ref` without depth.

The service defaults to `http://127.0.0.1:18765` (the demo configuration). Use
`--manipulation-url URL` to change it. Robot assets and robot-specific metadata
are cached under `./.cache/robots/<hash>/`; resolved base placement is stored
separately under `./.cache/mounts/<hash>/`. Override the cache root with
`--manipulation-output`. The service must share access to the robot directory.
Assets remain available for the server's robot registrations.

Identical resolved robot geometry, registration settings, and authored initial
joints reuse the export and prepared service model. Live joint observations do
not affect the key. A placement-only change reuses the robot export. Cache hits
verify file checksums and rebuild missing or damaged artifacts. Writers use a
process lock and publish completed staging directories by rename.

Each setup creates a fresh scene/session and assembles `ManipulationConfig` in
memory. Server URLs, scene IDs, and execution settings are not written into the
robot cache. Setup prints separate export/cache and service preparation timings.
See the [preparation API](vlm_manipulation_tools.md#cached-robot-preparation).

For unattended iterations, save compact model/tool events, camera snapshots,
and the evaluator report:

```bash
uv run --locked python -m examples.experiments.cube_stack_vlm \
    --no-viewer --exit-on-end --log-dir /tmp/cube-stack-run
```

The default budget is 1000 control steps. Tool and model calls do not advance
simulation time. Automatic setup requests full trajectory chunks up to 1024
steps. The controller uses bounded joint-position feedback to correct static
tracking error before closing or releasing the gripper. Completion checks both
joint settling and measured tool pose (3mm translation, 0.03 radians rotation).

The example uses a 0.25ms physics timestep (`--physics-timestep`), with the
existing 50ms control period. At 1ms, the lightweight wrist exhibited numerical
chatter and lost grasps during transport. Masses, friction, actuator limits, and
task success criteria are unchanged. The prompt uses slow approaches, gradual
gripper closing, Cartesian carrying, and a small release gap above the support.

Automatic setup supports a single modular arm with one `gloria_m` gripper,
including the default embodiment. For other embodiments, the existing explicit
configuration override remains available:

```bash
uv run --locked python -m examples.experiments.cube_stack_vlm \
    --manipulation-config /path/to/manipulation-config.json
```

The override JSON contains keyword arguments for `ManipulationConfig`; its robot
and any scene must already be registered. `--smoke` alone skips service setup and
uses only the two joint tools, preserving the offline simulator check.
See [manipulation configuration](vlm_manipulation_tools.md).

Automatic setup registers fixed workspace boxes, including the tabletop and
backdrop wall. The table is partitioned around the fixed base's collision footprint
(plus 1cm) because the simulator permits intentional mounting contact and the
service lacks per-obstacle link exemptions. Collision checks cover that registered
static scene and robot self-collision. Changing jaw
geometry, grasped objects, and contact during closing are not modeled by the robot
registration. These approximations do not establish collision-free operation
for arbitrary embodiments or scenes.

## Reuse the interface

The viewer has no simulator dependency. Attach the same callable observer to
the controller and both model clients:

```python
from controller.viewer.server import ControllerViewer

with ControllerViewer(port=8080) as viewer:
    planner_client = OpenAIAgentClient(model, observer=viewer, role="planner")
    actor_client = OpenAIAgentClient(model, observer=viewer, role="actor")
    # Close clients in your application's finally/ExitStack cleanup.
    controller = VLMController(
        context, planner=PlannerAgent(planner_client), actor=ActorAgent(actor_client),
        tools=registry, initial_logical_actions=initial_logical, observer=viewer,
    )
    # Your runner: control(obs), env.step(action), on_step(obs), on_episode_end(...).
```

The viewer uses plain JavaScript and a Python HTTP server, with a 50% conversation,
25% camera, and 25% orbitable Viser scene layout (stacked on narrow screens).
Requests and tool calls align right; replies and results align left. Model requests
include immutable image previews labelled by their actual role and camera, such as
`subgoal_start/front` or `current/front`. Model names appear beside plan revision.

Install `uv sync --extra visualization` for the 3D pane. The cube-stack runner
attaches the exported robot automatically and updates it from measured joint and
base poses. SAM3/grasp results send world-space clouds and grasp pose glyphs on a
viewer-only channel. Geometry is replaced by the latest perception/grasp result,
labelled with its capture step, and remains visible after the episode ends. It
represents observed surfaces, not hidden geometry or collision-validated grasps.
Drag to orbit, right-drag to pan, scroll to zoom, or use Expand for a larger view.
The Viser server uses a separate available port on the same host; remote users
must expose/forward that port as well as the dashboard port. Without Viser, the
camera/conversation viewer remains usable and shows an installation hint.

For another runner, call `viewer.configure_robot(urdf_path,
world_from_base=pose, joints=measured_joints)` and include `manipulation_obs.world_from_base`
in controller observations for a moving base. No Node build is required. `viewer.url` contains its local address;
`port=0` chooses an available port.

Observers receive detached event dictionaries. Controller events contain
`state` snapshots, excluding live tool objects and fixed subgoal-start image
buffers; observation events also contain `ImageObservation` snapshots. Model
events contain role, model name, request ID, and request/response details. Custom
agents still produce controller events, but must emit their own model events to
show their complete prompts and raw responses. An observer can also fan events
out to a logger. Keep it fast: callbacks run synchronously; callback exceptions
produce warnings and do not abort control. No observer or viewer import is
required for normal headless use.

## Verification

```bash
uv run --locked python -m unittest \
    tests.test_cube_stack_setup tests.test_manipulation_registry \
    tests.test_web_viewer tests.test_vlm_debug tests.test_vlm_controller tests.test_vlm_agents tests.test_vlm_runner
uv run --locked python -m examples.experiments.cube_stack_vlm \
    --smoke --steps 3 --exit-on-end
```

The unit tests include the local HTTP dashboard and optional legacy Viser server, fake model HTTP responses, observer
isolation, subgoal/replan transitions, raw invalid model output, command timing,
gripper persistence, and runner termination/error handling. The smoke command
uses the actual MuJoCo cube-stack task and camera rendering.
The setup test runs the default entry point with a service double, verifies all
six tools, checks exported URDF forward kinematics against MuJoCo, and projects
observed RGB-D pixels using the supplied calibration. Live validation also checked
SAM3 segmentation, calibrated box grasps, scene-aware IK, and trajectory planning.
On 2026-10-11, two real `gpt-6-sol` planner/actor episodes (seeds 0 and 1) completed
the default task: both returned `success: true`, in 436 and 442 control steps,
without tool errors. The first took approximately 137 seconds wall time including
model calls. The deterministic physics diagnostic also succeeded (438 steps,
approximately 34 seconds). This validates the default cube task, not arbitrary
objects or robot configurations. Evidence is written under
`manipulation_tools/data/cube_stack_validation/` in the development workspace.

Warm cached setup measured approximately 0.5–1.1 seconds, compared with roughly
103 seconds for the former export/preparation path. The GPU service remains warm
across iterations. Restart a previously running service after updating backend
code; an old process does not automatically load the new planner.
