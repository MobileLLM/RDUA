# SwarmAgent Robot Editor

[简体中文](README-zh.md)

The Robot Editor opens and creates modular robot YAML files in
`byorobotsim/envs/robot/`. Add arms, revolute joints, and tools from the module
palette. Use the assembly tree and 3D preview to inspect connections and edit
default joint poses. The editor shows the generated YAML and checks the draft
with the simulator before saving. Imported robot definitions are available as
read-only YAML.

## Run

Use Node.js 24 and npm. Set up the Python dependencies with `uv sync --locked`
from the RDUA supplement's `code/` directory. Then run the launcher from
`code/benchmark/`.

```sh
./scripts/run_robot_editor.sh --hostname 127.0.0.1
```

Open [the editor](http://localhost:3000). The launcher installs the locked npm
dependencies on first use. It uses the supplement's Python environment when
present and falls back to `benchmark/.venv/bin/python`. Set `SWARMAGENT_PYTHON`
to use a different interpreter or `SWARMAGENT_ROOT` to open a different
benchmark checkout.

## Verify

Run these commands from `tools/robot_editor/`.

```sh
npm test
npm run typecheck
npm run build
```

Robot saves check the loaded SHA-256 revision before replacing existing YAML.
