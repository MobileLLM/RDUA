# SwarmAgent Workspace Editor

Local Next.js editor for reusable workspace layouts and styles, modular robots, and task YAML documents.
defined by SwarmAgent. It provides a searchable asset catalogue, Z-up 3D scene,
lossless inspectors, undo/redo, read-only generated YAML, draft recovery,
authoritative Python validation, and revision-aware atomic saves.

## Run

From this directory:

```bash
npm install
npm run dev
```

Open <http://localhost:3000>. The editor locates the repository two directories
above this app. Set `SWARMAGENT_ROOT` to override that location.

## Verify

```bash
npm test
npm run typecheck
npm run build
```

The local API never accepts paths as document IDs. Existing files are saved
only when their SHA-256 revision matches, and new documents are created only
when no file with that ID exists.
