# Coding agent authentication and session

[Simulator API](simulator.md) · [中文说明](session-zh.md)

Run one design session from the main repository root:

```bash
uv run python -m codesign.coding --help
uv run python -m codesign.coding \
  --suite suite01-easy-1 --layout layout01 --style style01 \
  --model gpt-6.1-sol --robot-kind franka \
  --episode-seconds 0.06 --max-trials 2 --wall-seconds 180
```

Use a model available through your host provider. The short horizon above checks
the integration; it is too short to solve the door tasks. Omit those budget
overrides for normal design. Omit `--robot-kind` for modular hardware.
An omitted `--output` creates a fresh timestamped run under
`.log/codesign/coding/{suite}/{LxxSxx}/`. Explicit output paths must be fresh.

The launcher exports the selected inputs, verifies Bubblewrap isolation, inherits
authentication, starts the simulator and inference services, and runs one Codex
process in `/work`. Codex reads the selected design/deployment skill and
`/work/AGENTS.md`. It can submit trials through the socket client and receives
terminal evaluator feedback. The model and reasoning effort are explicit run
settings; host MCP servers, apps, hooks, sessions, history, and unrelated
configuration are excluded.

After session teardown, the command automatically freezes the submitted files,
scores each final task/seed with fresh offline workers, and writes videos and
reports. Exit 0 means evaluation and recording completed; task success is a
separate measurement. Invalid submissions or execution errors exit 1;
interruption exits 130. See the [complete workflow](README.md) and
[final scoring checks](final-scoring.md).

## Authentication and network scope

Host state is read from `$CODEX_HOME`, or `~/.codex` when unset. The selected
`model_provider` and its inference settings come from `config.toml`.
The launcher copies reusable `auth.json` into fresh writable state, allowing
refresh without updating the host file. `--auth-file /absolute/path/auth.json`
overrides this file; it does not select a different provider.

Custom HTTPS Responses providers may use `env_key`, static `http_headers`,
`env_http_headers`, or `experimental_bearer_token`. Only explicitly referenced
credential variables are forwarded. `CODEX_API_KEY` is supported for OpenAI
authentication. Command-backed credentials, keyring-only or ephemeral login
without an export, local providers, and non-HTTPS/non-443 provider URLs fail
explicitly. URL credentials, query strings, and fragments in `base_url` are
rejected; provider `query_params` can be inherited privately.

The generated `sandbox/agent-state/config.toml` is loaded normally. File-backed
credentials and optional `credential-env.json` live in that same private state.
State directories have mode `0700`, credential/configuration files `0600`.
Sandbox teardown deletes the entire `agent-state/` directory, including copied
or refreshed credentials and configuration, before final scoring begins.
Credential environment values are read inside the sandbox and never passed as
Bubblewrap arguments. The public export contains no credentials.

Direct networking remains blocked. A loopback CONNECT proxy inside the sandbox
uses only `/run/codesign/inference.sock`. The host gateway accepts exact
authorities from the trusted provider configuration: its HTTPS host on port 443
for a custom provider; `api.openai.com`, `chatgpt.com`, and `auth.openai.com` on
443 for the built-in provider. Redirects to other destinations are denied.
The gateway supports the host's `HTTPS_PROXY`/`https_proxy` HTTP CONNECT proxy,
including Basic proxy authentication; those proxy credentials stay on the host.

## Check setup without launching a model

This Python API check prepares a fresh run, checks the isolation boundary, and
tests the gateway with a TLS connection that sends no model request or token:

```bash
uv run python - <<'PY'
import json
import os
import ssl
from codesign.coding.agent.auth import prepare_auth
from codesign.coding.task_suite import TaskSuite
from codesign.coding.cli import parse_args
from codesign.coding.sandbox import Sandbox
from codesign.coding.services.inference import InferenceGateway

config = parse_args([
    '--suite', 'suite01-easy-1', '--layout', 'layout01', '--style', 'style01',
    '--model', 'gpt-6.1-sol',
])
with Sandbox(config.sandbox_dir) as sandbox:
    suite = TaskSuite(config, sandbox)
    sandbox.verify()
    auth = prepare_auth(config, sandbox.agent_state)
    print('Run:', config.output)
    print('Safe provider metadata:', auth.metadata())
    print('State permissions:', oct(sandbox.agent_state.stat().st_mode & 0o777))
    for path in sandbox.agent_state.iterdir():
        assert path.stat().st_mode & 0o777 == 0o600
        print('Private file:', path.name, 'mode 0600')
    host, port = sorted(auth.destinations)[0]
    with InferenceGateway(
        sandbox.sockets / 'inference.sock', auth.destinations,
        upstream_proxy=os.environ.get('HTTPS_PROXY') or os.environ.get('https_proxy'),
    ) as gateway:
        sandbox.expose_socket(gateway.path, '/run/codesign/inference.sock')
        script = f'''
import json, socket, ssl
def connect(destination):
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sock.settimeout(25)
    sock.connect('/run/codesign/inference.sock')
    sock.sendall(json.dumps({{'destination': destination}}).encode() + b'\\n')
    return sock, sock.recv(1)
for destination in ('example.invalid:443', {host!r} + ':80'):
    sock, reply = connect(destination)
    assert reply == b'0'
    sock.close()
sock, reply = connect({host!r} + ':443')
assert reply == b'1'
with ssl.create_default_context().wrap_socket(sock, server_hostname={host!r}) as tls:
    print('Allowed TLS connection:', tls.version())
print('Rejected unauthorized host and port; no model request sent')
'''
        sandbox.run(['/opt/venv/bin/python', '-c', script], timeout=45)
    assert not gateway.path.exists()
    assert not list(config.result_dir.iterdir())
print('Gateway stopped; result/ remains empty')
PY
```

Expected: isolation verified, sanitized provider metadata, `0700`/`0600`
permissions, successful TLS handshake, rejected unauthorized host/port, and
removed endpoint. This requires the configured provider to be reachable, but
does not launch Codex. For a custom `CODEX_HOME`, set it before the command.
For environment-key checks, call `prepare_auth(config, empty_state,
environment={...})` with the selected host directory and referenced variables.
Never print the returned `environment`, `secrets`, or generated file contents.

## Session records and cleanup

`sandbox/private/invocation.json` contains the explicit prompt/model, selected
inputs, safe provider metadata and authentication source kinds. `codex.jsonl`
captures events; `codex.stderr` captures diagnostics. Both streams filter known
credential values, credential fields, Bearer tokens and JWTs before writing.
Lines above 1 MiB are omitted; each stream retains at most 64 MiB and continues
draining after that limit. `session.json` records exit code, elapsed time,
`completed`, `agent_error`, `wall_timeout`, `interrupted`, or `launch_error`,
and whether log capture failed. These records remain private; `result/report.json` includes process outcome
and conservative token usage accounting from completed-turn events.

The launcher mounts the standalone Linux Codex binary and available
`codex-code-mode-host`/`codex-exec-server` companion executables explicitly.
Wrapper-script installations are unsupported. No host installation directory
or host Codex configuration tree is mounted.

To check timeout cleanup, repeat the run command with `--wall-seconds 1` and
a fresh output. Expect `wall_timeout`, removed sockets, and a report with explicit unavailable
rows if the agent had no time to submit valid artifacts.
To check interruption, interrupt a running command with Ctrl-C or SIGTERM;
expect exit 130 and `interrupted` in `session.json` once the session has started.
Normal exit, timeout, interruption, and partial startup stop the entire sandbox
process namespace and close both service endpoints. The `agent-state/` directory
is deleted; work and private diagnostics are retained. Final scoring workers use fresh sandboxes with read-only artifacts and no
credentials, simulator socket or inference endpoint.

Codex behavior references: [provider and credential configuration](https://developers.openai.com/codex/config-reference/)
and [non-interactive execution](https://developers.openai.com/codex/noninteractive/).
