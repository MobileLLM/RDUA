# Sandbox, session, and evaluation

The host owns the benchmark simulator and evaluator. The design agent runs in a Linux Bubblewrap sandbox with exported inputs, a writable workspace, and two explicit service connections: candidate simulation and model inference. After design ends, the host closes those connections and scores a frozen submission using new offline controller sandboxes.

## Components and connections

```mermaid
flowchart TD
    Runner[Host experiment runner] --> Session[Design sandbox: one Codex session]
    Session --> Files[Editable hardware, mounts, and controllers]
    Session -->|HTTPS through inference.sock| Gateway[Host inference gateway]
    Gateway --> Provider[Configured model provider]
    Session -->|YAML reset and action steps through simulator.sock| Trials[Host simulation service]
    Trials -->|Observations and trial feedback| Session
    Runner -->|After design teardown| Freeze[Freeze expected submission files]
    Files --> Freeze
    Freeze --> Evaluator[Host final evaluator]
    Evaluator -->|Context and observations over pipes| Worker[Offline controller sandbox per task and seed]
    Worker -->|Actions over pipes| Evaluator
    Evaluator --> Results[Reports, measurements, and videos]
```

[`run.py`](../codesign/run.py) orders these phases. `TaskSuite` prepares the assignment and builds environments for both trial and scoring use. [`Sandbox`](../codesign/sandbox/runtime.py) owns isolated processes and mounts; it does not run physics itself.

## Filesystem and process isolation

Bubblewrap uses separate namespaces (`--unshare-all`), drops capabilities, and creates a new process session. It exposes runtime dependencies and only explicitly mounted experiment files. Host repository paths, task implementation imports, evaluator code, and private run diagnostics are not exported through the public SDK.

| Sandbox path during design | Host source | Access/purpose |
| --- | --- | --- |
| `/opt/codesign` | `sandbox/public/` | Read-only assignment inputs, SDK, schemas, tool/arm assets, deployment skill, and protocol clients. |
| `/opt/venv` | Installed Python environment | Read-only runtime and dependencies. |
| `/work` | `sandbox/work/` | Writable assignment workspace; submit under `/work/design/`. |
| `/home/agent/.codex` | Temporary `sandbox/agent-state/` | Writable sanitized Codex configuration and copied credentials during design. |
| `/run/codesign/simulator.sock` | `sandbox/sockets/simulator.sock` | Explicit connection to host trials. The host socket directory is not mounted. |
| `/run/codesign/inference.sock` | `sandbox/sockets/inference.sock` | Explicit connection to the inference gateway. |
| `/tmp` | Private tmpfs | Temporary sandbox-local files. |

The runtime starts with an explicit environment rather than inheriting the host environment wholesale. A startup probe checks permitted/forbidden SDK imports, writable work versus read-only public files, hidden host paths, and blocked direct networking before authentication and the design session begin.

## One supervised design session

The runner launches one standalone Linux Codex executable using `codex exec`, the configured model, and reasoning effort. It mounts available companion executables and passes the generated assignment and deployment skill to the agent. The launcher controls isolation through Bubblewrap; Codex itself runs with its internal sandbox set to `danger-full-access` inside that boundary. There is no unrestricted host shell or general network connection.

The agent edits `/work/design/` and can run local Python tools. Hardware, mounts, and reset poses must serve all tasks; each task gets its own standalone controller. `--wall-seconds` measures the supervised design process, excluding input preparation and final scoring. Normal completion, process errors, timeout, or interruption trigger process teardown and session logging.

Authentication/provider configuration comes from the host Codex state. Reusable credentials are copied to temporary state so refreshes do not modify the host file. `--auth-file` overrides the credential file, not the provider. See [authentication and session logs](session.md) for supported providers, credential sources, redaction, and startup troubleshooting.

## How inference reaches the model

The sandbox has no direct external network access. A sandbox-local HTTP CONNECT proxy relays HTTPS connections over `inference.sock` to the host's [`InferenceGateway`](../codesign/services/inference.py). The gateway permits only configured inference destinations on port 443, forwarding encrypted traffic to the provider. If configured, it uses the host's HTTPS proxy.

This access exists for the design session. Final controller workers have no inference socket or credentials and must execute their submitted code offline.

## How trials reach the simulator

The exported `Simulator` client connects over the mounted Unix socket. Physics and evaluator state remain in the host simulation service:

1. `reset(task_id)` reads candidate hardware/mount YAML from `/work/design/` and sends its contents. It does not send controller Python to the host.
2. The service counts an accepted reset, cycles the shared trial-seed list, validates the [hardware policy](hardware_policy.md), and constructs the selected task environment. It returns context and the first observation.
3. The agent constructs its controller locally from `sim.context`. Each `step(action)` sends bounded action vectors, advances 0.02 simulated seconds, and receives observations, diagnostics, and completion status.
4. Terminal replies include measured trial results. Resetting or closing an unfinished episode records partial measurements and a lifecycle stop reason.

Each connection owns its active environment, but all connections and tasks share one reset budget and seed sequence. Accepted resets consume budget even when candidate validation fails; malformed protocol requests are rejected before reset accounting. Budget exhaustion leaves an existing trial intact.

The [input type](input_type.md) controls returned data: ground truth includes portable local planning geometry and privileged observations; RGB-D returns sensor frames and proprioception with restricted diagnostics. See [the simulator API](simulator.md) for a complete trial loop and client methods.

## Handoff to the evaluator

The runner first stops design processes, closes simulator and inference services, removes sockets, and deletes temporary agent state. Only then does [`Evaluator.finalize()`](../codesign/evaluation/evaluator.py) freeze the expected hardware/mount YAML and per-task controller files into read-only copies with hashes. It can still attempt finalization after a design failure if assignment preparation reached the point where a suite exists; the report records the session outcome.

For every task/scoring-seed pair, the evaluator creates a fresh host environment and a new `Sandbox` for the controller worker. Workers receive read-only submission files and the public SDK, without design workspace edits, credential mounts, or service sockets. RGB-D workers receive an explicit file allowlist of hardware/mount YAML and their own task controller so earlier scoring metrics cannot enter the sensor boundary.

The host sends context and observations over stdin/stdout pipes and receives actions; the worker never owns the live environment or evaluator. It checks the selected [controller interface](controller_type.md) and is subject to the per-request `--controller-timeout`, including first import/initialization. Scoring uses separate seeds, does not spend design trials, and can run up to `--score-workers` episodes concurrently. The host records the final reports and videos; see [final scoring](final-scoring.md).

## Diagnostics and cleanup

Inspect `sandbox/private/` on the host:

| Path | Purpose |
| --- | --- |
| `invocation.json` | Command, assignment settings, and sanitized provider metadata. |
| `codex.jsonl`, `codex.stderr` | Captured/redacted agent events and startup/request errors. |
| `session.json` | Exit code, elapsed time, capture status, and stop reason. |
| `trials/<number>/` | Recorded reset request, validated YAML, actions, and result where available. |
| `trial-service-errors.log` | Detailed host trial exceptions behind short client error codes. |
| `evaluation/` | Offline controller stderr and scoring worker diagnostics. |

Sandbox cleanup terminates owned processes and removes temporary agent state; service cleanup removes sockets. Work, frozen submissions, and diagnostics remain for inspection. For errors before a session starts, inspect stderr; isolation verification runs before credential setup. The [experiment guide](codesign.md#follow-the-run-and-inspect-results) describes output paths, progress, and exit codes.
