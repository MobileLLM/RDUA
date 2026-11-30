# Workspace and task catalogue

The catalogue shows both task suite and individual task counts. Beside the total
suite count, the home page breaks down suites by difficulty using the same green
(easy), amber (medium), and red (hard) badges as the task list. Tasks are grouped
by suite, with the suite name, ID, difficulty, and task count. Search matches
suite names and difficulty as well as task instructions. Each suite declares
its single workspace in `suite.json`; a workspace can have multiple suites.


A local, light-mode catalogue with a collapsible workspace sidebar, searchable
home cards, compatible layout/style selectors, interactive Viser scenes, region
and RGB XYZ mount annotations, every authored MuJoCo camera preview, and a
searchable task accordion. Expanding a task loads its scenario objects and
initial articulation states in both the 3D view and camera previews. Collapse it
or choose **Workspace only** to restore the workspace.
Workspace and task names use PascalCase monospace titles, such as `ServerRack`
and `OpenDoor`; authored identifiers and source filenames stay the same.
Expanded task cards also list extended observation keys, dimensions, and
descriptions from each task's YAML `extended_observations` mapping. Shapes use
NumPy notation, including `(N, 7)` for variable-length wiping targets. These
optional float32 fields live under `obs["privileged_obs"]` when
`allow_privileged_obs=True`. Python computes the values; the catalogue reads
their descriptions directly from YAML without importing task implementations.
See [the task observation contract](../../byorobotsim/envs/task/README.md) for
the declaration format and live verification command.

Choose **Show Robots** on a workspace page to browse saved designs by layout,
style, task suite, and sample ID. Sample options are scoped to the selected suite,
including separate Modular and Franka identities; the suite is preserved in links. The Viser scene shows the robots at their authored
mounts and initial poses. The page lists recorded task videos, including
failed episodes, alongside design details and a table with task reward, effort,
module cost, and success. Missing values are marked `N/A`.

**Design trials** (or **Deployment trials** for Franka) shows `trial_count` from
`report.json`: accepted simulation reset requests during design, including setup
failures and unfinished trials. Final scoring episodes are excluded. Older
samples without a recorded count display `N/A`.

The **Session token usage** card shows the whole design/deployment session's total,
input, output, cached input, and reasoning output tokens from `report.json`
(or `results.log` for legacy samples). **Cost (USD)** appears beside total tokens,
using the report's recorded total token cost. This is a
token cost estimate, separate from the robot's module cost. Missing costs show `N/A`.
Total tokens are input plus output; cached input and reasoning output are already
included subsets. The card displays only token counts and USD cost.
The `robot_design` and `deploy-franka` workflows measure cumulative usage deltas
across all tasks and revisions through the final snapshot before writing the log.
Older logs without token counters display `N/A`; counts are never estimated.

Robot designs are discovered under `--robot-dir`, which defaults to
`.log` in the supplement root. All nested groups are scanned, including
`.log/franka`, `.log/modular`, `.log/modular_base`, and `.log/modular_rgbd`.
Runs use `[<group>/...]<suite>/L01S01/<timestamp>/result/`; the timestamp is the sample ID.
The source folder is preserved in sample links, video URLs, and scene selection,
so matching run IDs in different groups remain separate.
The catalogue reads `report.json` alongside `results.log` and serves MP4 files
from the result's `demo/` directory. Only published results are scanned;
sandbox and trial artifacts are excluded. The scene uses `mount.yaml`
and the numbered robot YAML files; mount hardware key `robot` refers to
`robot_1.yaml`, and keys such as `robot_2` refer to the matching numbered
file. Robot scenes are cached separately from workspace and task previews.
The **Input type** value shown in the design details comes from
`result/report.json`'s `input_type`; for reports that do not contain it, the
catalogue falls back to the run-root `config.json` (`<timestamp>/config.json`).
Existing coding runs have been populated with `input_type: ground_truth`; any
older sample that still lacks both fields is treated as `ground_truth`.
For legacy samples, set `--robot-dir byorobotsim/envs/task` to read
`<suite>/robots/L01S01/001/` and `<suite>/franka/L01S01/001/`.
Franka deployments use `robot.yaml` and
`mount.yaml`. The sample selector distinguishes **Modular** and **Franka** even
when their suite, layout/style, and numeric ID coincide. Franka pages show
deployment duration and trial counts and omit module cost. Their scenes and videos
remain separate from modular designs.

Coding runs with `robot_kind: adaptive-franka` appear separately as **Adaptive
Franka** samples. Their `robot.yaml` may omit `base_structure` for direct
mounting or include a rigid arm-block support; the scene viewer renders either
configuration. Adaptive-Franka task results include module cost, which is zero
for direct mounts and counts support blocks for supported assemblies.

Coding runs with `robot_kind: ur5` appear as **UR5** samples, with deployment
details, task results, and recorded demos. Their scenes load the imported arm
from `robot.yaml` and its instances from `mount.yaml`. UR5 task tables omit
module cost. Runs without saved hardware still show their report's task results;
their robot count is `N/A` and no robot scene is available.

Franka `robot_frame` bindings support optional `mount_yaw` in `mount.yaml`
(radians, default `0`). It rotates the robot about the workspace mount's local
+Z normal while keeping the contact point and normal fixed, including on walls
and tilted supports. Viser uses the shared mount loader for robot placement.
In robot views, occupied mount axes show each binding's yaw-adjusted support
frame, labeled with its robot instance, binding ID, and yaw in degrees; unused
mounts show the original workspace axes. **Scene annotations** lists both the
original workspace frames and the robot bindings with yaw in radians and
world-space WXYZ quaternions on hover. Editing `mount.yaml` invalidates that
sample's cached scene. Modular `robot_face` bindings do not accept `mount_yaw`.

## Run

From the repository root, using the existing project dependencies:

```sh
uv run python -m tools.catalogue --port 8080
```

Open [the local catalogue](http://127.0.0.1:8080). Use `--port 8090` if occupied.
Optional flags: `--host` (default `127.0.0.1`), `--preview-width` (default `960`),
and `--robot-dir /path/to/coding` to select a different robot result root.
For a remote machine, forward the selected HTTP port through SSH and open its
forwarded localhost address. Browser assets, scene embeds, and images use that
one HTTP origin; no frontend build, CDN, or browser-facing WebSocket port is needed.

The first visit to a scene compiles it and renders cameras in a background queue.
Subsequent visits return source-aware cached results immediately, even while
another scene is rendering. Current camera previews appear while a missing 3D
embed is prepared, and are reused without rerendering. Missing home-card previews
generate only PNGs on demand. Reload the page to discover newly added packages.
Task preview composition reloads a suite's Python registry and helpers when its
Python sources change, so a running catalogue includes newly added procedural
spots and obstacles. A task missing from an explicit `TASK_TYPES` registry raises
a render error instead of caching a scene without its task visuals.

## Refresh previews after environment changes

```sh
# All workspace variants and all associated task variants.
uv run python -m tools.catalogue.render_previews --workspace 01_door

# Only one task, across all compatible variants.
uv run python -m tools.catalogue.render_previews --workspace 01_door --task close_door

# Entire library; force regeneration when necessary.
uv run python -m tools.catalogue.render_previews --force
```

Additional filters: `--layout layout01`, `--style style01`, and
`--task <suite_id>/<task_id>`. `--width` sets PNG width while preserving each
camera's authored aspect ratio. Camera tiles display authored resolution;
enlarging a tile also shows PNG resolution. All authored cameras are rendered,
including cameras parented to articulated entities.

Workspace PNGs:
`byorobotsim/envs/workspace/<workspace_id>/preview/L01_S01_<camera_id>.png`.
Task PNGs:
`byorobotsim/envs/task/<suite_id>/preview/L01_S01_<task_id>_<camera_id>.png`.
Keep these PNGs with environment changes, as required by the root `AGENTS.md`.
Task suites are associated by declared `workspace_type`, even when suite and
workspace folder names differ.

## Implementation

The frontend is buildless HTML, CSS, and JavaScript. A standard-library Python
HTTP server discovers YAML and validates scene selections against that discovery.
Scene composition uses the validated workspace/task loaders and the existing
`examples/viewer/view_scene.py` MuJoCo compiler. EGL rendering needs working
headless OpenGL support; set `MUJOCO_GL=osmesa` before launch when using an
appropriately configured OSMesa installation instead.

Viser and mjviser convert the compiled model into native interactive Viser HTML
embeds. Each browser tab has independent orbit/pan/zoom controls. Scenes show the
authored initial state; the catalogue does not advance physics or run controllers.
Regions use translucent green boxes or surface patches. Mounts use labeled red X,
green Y, and blue Z axes. Native Viser controls expose the scene hierarchy. Camera
PNGs show the clean scene without annotation overlays. Camera tiles enlarge in a
dialog; the 3D panel supports view reset and fullscreen where permitted.

Transient HTML and manifests live in ignored `runs/catalogue/`. The cache tracks
asset/source timestamps and sizes plus render dimensions. Discovery reuses parsed
YAML until its sources change; cached scenes avoid native imports and render-queue
polling. HTTP responses compress text and revalidate assets with ETags. Cameras
with matching preview dimensions share a render context. One worker owns native
rendering and a temporary loopback-only Viser serializer server; its port is not
needed by the browser. Failures appear in the page and make the preview command
exit with a nonzero status.
