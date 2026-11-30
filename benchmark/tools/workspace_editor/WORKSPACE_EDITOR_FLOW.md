# Workspace Editor Flow

This document describes how the local Workspace Editor reads, edits, validates,
and safely saves the three persisted document kinds:

| Kind | Stored in | Purpose |
| --- | --- | --- |
| `workspace_layout` | `byorobotsim/envs/workspace/<type>/layouts/<id>.yaml` | Reusable physical geometry, fixtures, regions, and cameras |
| `workspace_style` | `byorobotsim/envs/workspace/<type>/styles/<id>.yaml` | Reusable semantic appearances, assets, and lighting |
| `robot` | `byorobotsim/envs/robot/<id>.yaml` | Modular robot topology, poses, and cameras |
| `task` | `byorobotsim/envs/task/<type>/<id>.yaml` | A workspace type, robot instances, and layout-owned region bindings |

The editor is a local Next.js application. It locates the repository two
directories above `tools/workspace_editor` unless `SWARMAGENT_ROOT` is set.

## Overview

```text
Disk YAML
   │
   ▼
Document API ──► Editor session ──► Sidebar / Inspector / 3D canvas
   │                    │
   │                    ├── immediate client checks
   │                    ├── browser draft recovery
   │                    └── debounced authoritative validation
   │                                      │
   ▼                                      ▼
Atomic, revision-checked save ◄── Save only when validation passes
```

The browser holds an editable session. Disk documents remain unchanged until a
valid save succeeds.

## 1. Discovering and opening documents

When the editor starts, it requests the document lists for workspace, robot,
and task in parallel. The current tab opens its first available document.

Opening a document follows this sequence:

1. `GET /api/documents/<kind>/<id>` reads and parses the YAML file.
2. The server calculates a SHA-256 revision from the exact bytes on disk.
3. The server runs authoritative validation and includes its diagnostics in
   the response.
4. The browser creates (or reuses) a session containing the document, disk
   revision, saved snapshot, undo/redo history, and diagnostics.
5. The browser checks IndexedDB for a different unsaved draft and offers to
   recover or discard it.

Document IDs are restricted to letters, digits, underscores, and hyphens. The
server resolves every document path beneath its expected document directory;
the client never supplies a filesystem path.

## 2. Editing a session

The sidebar supplies creation and selection actions, the inspector edits the
selected item, and the canvas displays the current session model.

Each edit goes through the Zustand editor store:

```text
UI action
  → updateDocument(label, mutator)
  → deep-clone document before and after the mutation
  → append an undo entry (keeping the latest 100)
  → clear redo history
  → run client validation
  → mark validation state idle
```

Undo and redo restore a recorded snapshot and rerun the same client checks.
The document is considered dirty when it differs from the saved snapshot (or
when it is a newly created document).

New documents begin only as browser sessions. They do not create a YAML file
until their first successful save.

### Task references

For a task session, the editor loads the selected workspace and the first
selected robot document. Those in-memory documents are supplied to validation
so that a task draft can be checked against related drafts before they are
saved. The task UI currently configures one robot choice at a time.

## 3. Draft persistence

If the session is dirty, the browser writes a local IndexedDB draft after
550 ms. Draft persistence is best-effort: a failure does not change the
in-memory document or its validation result.

On a successful disk save, the editor removes the corresponding browser draft.

## 4. Validation

Validation has two layers. The first is quick feedback in the browser; the
second is the source of truth and controls saving.

### Client preflight

The client validator runs after every document mutation. It reports common
shape and policy problems immediately, including:

- workspace entity ID presence/uniqueness and positive box sizes;
- robot module ID uniqueness, module type, arm cell dimensions, joint/gripper
  faces, controller-field overrides, basic topology counts, and gripper
  terminal placement; and
- task ID/workspace/robot selection plus required mount fields.

If any client diagnostic is an error, the editor does not send the debounced
server validation request. The Save button is disabled whenever errors exist
or validation is pending.

### Authoritative validation

After 700 ms without another edit, a client-valid draft is sent to
`POST /api/validate/<kind>`. Save invokes the same request immediately before
writing. The Node server launches `server/validate_document.py` using
`.venv/bin/python` by default, or `SWARMAGENT_PYTHON` when configured.

The Python validator executes this ordered pipeline:

```text
draft YAML
  → Draft 2020-12 JSON Schema validation
  → kind-specific editor policy
  → sim.core parsing and semantic checks
  → { valid, diagnostics }
```

Schema errors stop the later stages, which prevents secondary semantic errors
from obscuring the original malformed field.

| Document | Schema | Policy and semantic checks after schema success |
| --- | --- | --- |
| Workspace | `byorobotsim/schemas/workspace.schema.yaml` | Unique entity/camera IDs, then `Workspace.from_spec` validates the reusable scene model. |
| Robot | `byorobotsim/schemas/robot.embodiment.schema.yaml` | Allowed modules (`arm`, `joint`), positive fractional centimetre units, centered faces, inherited controller defaults, then `RobotSpec.from_spec` checks topology, connections, and cameras. |
| Task | `byorobotsim/schemas/task.schema.yaml` | Filename/`id` agreement, workspace and robot resolution, robot construction, initial-pose forward kinematics, and mount validation. |

Task mount validation verifies that referenced robot faces and workspace box
entities exist; a primary mount belongs to the root module; the mount region is
on and inside a box face; robot and workspace faces oppose; and the mount
region is large enough for the selected robot face footprint.

Each diagnostic has a severity, stable code, human-readable message, JSON
Pointer, and optionally an entity ID. Any error-severity diagnostic makes the
document invalid. A validator launch/crash/response failure is also treated as
an invalid result, so validation fails closed.

## 5. Saving safely

```text
Save or Cmd/Ctrl+S
  → run authoritative validation
  → stop and show diagnostics if invalid
  → PUT /api/documents/<kind>/<id> with expected disk revision
  → recheck authoritative validation on the server
  → atomically write only if the revision still matches
  → update session snapshot and remove browser draft
```

The `PUT` endpoint repeats validation; this is the hard safety boundary if a
client is stale or bypassed. It also rejects task documents whose YAML `id`
does not match the filename ID.

Before writing, the repository compares the provided revision with the current
SHA-256 revision of the on-disk file. A mismatch returns HTTP 409 and leaves
the file untouched. On success, the server writes a unique temporary file,
syncs it, atomically renames it into place, and syncs the directory.

## 6. What the user sees

The validation pill and lower drawer show the current error/warning counts.
The drawer lists diagnostics and displays the generated YAML as read-only.

- **No errors:** the draft may be saved once the authoritative request is no
  longer pending.
- **Errors:** Save is disabled; opening the validation drawer shows the
  affected JSON Pointer and diagnostic code.
- **Revision conflict:** the editor shows that the document changed on disk;
  reload before saving.
- **Unsaved draft:** the session is marked dirty, is retained locally when
  possible, and prompts before navigating away.

## Key implementation files

| Concern | File |
| --- | --- |
| Editor orchestration, debounced validation, save | `src/components/editor-shell.tsx` |
| Session state, history, client validation trigger | `src/store/editor-store.ts` |
| Fast browser checks and document defaults | `src/lib/domain.ts` |
| Browser API client | `src/lib/api.ts` |
| Validation API bridge | `src/server/validation.ts` |
| Authoritative Python validation | `server/validate_document.py` |
| Repository paths, revisions, and atomic writes | `src/server/repository.ts` |
| YAML document contracts | `../../byorobotsim/schemas/*.schema.yaml` |
| Semantic workspace/robot/mount contracts | `../../byorobotsim/sim/core/` |
