"""Launch one externally isolated Codex process with bounded, redacted private logs."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
from threading import Thread
import time
from typing import BinaryIO
from urllib.parse import quote

from ..config import RunConfig
from ..sandbox import Sandbox
from ..cli.events import ProgressCallback, emit
from .auth import AgentAuth, private_write


class _LogWriter:
    """Drain a pipe without unbounded lines, memory use, or raw credential logging."""

    def __init__(self, path: Path, auth: AgentAuth, on_progress: ProgressCallback | None = None) -> None:
        self.path = path
        self.failed = False
        self.truncated = False
        self.on_progress = on_progress
        variants = {variant for secret in auth.secrets for variant in
                    (secret, json.dumps(secret)[1:-1], quote(secret, safe="")) if variant}
        self.secrets = sorted(variants, key=len, reverse=True)
        self.names = ("access_token", "refresh_token", "id_token", "OPENAI_API_KEY",
                      "experimental_bearer_token", *auth.environment)

    def redact(self, text: str) -> str:
        """Preserve JSON event structure while filtering credentials in string content."""
        def clean(value: object) -> object:
            if isinstance(value, dict):
                return {self._redact_text(key): "[REDACTED]" if key.lower() in sensitive else clean(item)
                        for key, item in value.items()}
            if isinstance(value, list):
                return [clean(item) for item in value]
            return self._redact_text(value) if isinstance(value, str) else value

        sensitive = {name.lower() for name in self.names}
        try:
            value = json.loads(text)
        except ValueError:
            return self._redact_text(text)
        except RecursionError:
            return '{"type":"capture.notice","message":"deeply nested log line omitted"}\n'
        try:
            return json.dumps(clean(value), ensure_ascii=False) + "\n"
        except RecursionError:
            return '{"type":"capture.notice","message":"deeply nested log line omitted"}\n'

    def _redact_text(self, text: str) -> str:
        """Filter known values, credential fields, Authorization headers, and refreshed JWTs."""
        for secret in self.secrets:
            text = text.replace(secret, "[REDACTED]")
        for name in self.names:
            text = re.sub(r'(?i)(["\']?' + re.escape(name) + r'["\']?\s*[:=]\s*)("(?:\\.|[^"\\])*"|[^\s,}]+)',
                          r'\1"[REDACTED]"', text)
        text = re.sub(r"(?i)(bearer\s+)[A-Za-z0-9._~+/=-]+", r"\1[REDACTED]", text)
        return re.sub(r"\beyJ[A-Za-z0-9_-]+\.[A-Za-z0-9_-]+\.[A-Za-z0-9_-]+", "[REDACTED]", text)

    def drain(self, source: BinaryIO) -> None:
        """Retain at most 64 MiB per stream and discard entire oversized log lines."""
        try:
            descriptor = os.open(self.path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
            with os.fdopen(descriptor, "wb") as destination:
                written = 0
                dropping = False
                capped = False
                while block := source.readline(1024 * 1024 + 1):
                    if len(block) > 1024 * 1024 or dropping:
                        self.truncated = True
                        dropping = not block.endswith(b"\n")
                        if not dropping and not capped:
                            notice = b'{"type":"capture.notice","message":"oversized log line omitted"}\n'
                            if written + len(notice) <= 64 * 1024 * 1024:
                                destination.write(notice)
                                written += len(notice)
                        continue
                    if capped:
                        continue
                    clean = self.redact(block.decode("utf-8", errors="replace")).encode()
                    if written + len(clean) > 64 * 1024 * 1024:
                        self.truncated = True
                        capped = True
                        continue
                    destination.write(clean)
                    destination.flush()
                    written += len(clean)
                    if self.on_progress is not None:
                        try:
                            event = json.loads(clean)
                        except (ValueError, RecursionError):
                            continue
                        if isinstance(event, dict):
                            emit(self.on_progress, "agent", event=event)
        except BaseException:
            self.failed = True
            # Keep draining so a log I/O error cannot deadlock the design process.
            try:
                while source.read(65536):
                    pass
            except OSError:
                pass


@dataclass(frozen=True)
class SessionResult:
    """Measured design-process outcome, independent of subsequent offline scoring."""

    exit_code: int | None
    stop_reason: str
    elapsed_seconds: float


def launch_session(
    config: RunConfig, sandbox: Sandbox, auth: AgentAuth, *,
    on_progress: ProgressCallback | None = None,
) -> SessionResult:
    """Use fresh state and explicit model settings; reap the sandbox before returning."""
    executable = shutil.which("codex")
    if executable is None:
        raise RuntimeError("Install the standalone Codex CLI before launching a design session")
    binary = Path(executable).resolve(strict=True)
    with binary.open("rb") as stream:
        if stream.read(4) != b"\x7fELF":
            raise RuntimeError("A standalone Linux Codex executable is required; a wrapper script cannot run in the isolated runtime")
    entry = sandbox.public / "agent_entry.py"
    shutil.copyfile(Path(__file__).with_name("entry.py"), entry)
    sandbox.mount(binary, "/opt/codex")
    # Standalone releases discover these siblings relative to their own executable.
    for name in ("codex-code-mode-host", "codex-exec-server"):
        companion = binary.with_name(name)
        if companion.is_file():
            sandbox.mount(companion, f"/opt/{name}")
    sandbox.mount(sandbox.agent_state, "/home/agent/.codex", writable=True)
    sandbox.expose_socket(sandbox.sockets / "inference.sock", "/run/codesign/inference.sock")
    sandbox.expose_socket(sandbox.sockets / "simulator.sock")
    previous_environment = dict(sandbox.environment)
    skill = f"deploy-{config.robot_kind}"
    prompt = (
        f"Use ${skill} at /opt/codesign/.agents/skills/{skill}/SKILL.md. "
        "Read /work/AGENTS.md for the selected suite, layout, style, required tool and budgets. "
        "Complete this single design assignment: submit shared hardware and mount plus a controller "
        "for every selected task under /work/design/. Use the Simulator socket API to physically "
        f"validate and improve your candidate. Input type is {config.input_type}; follow the generated "
        "AGENTS.md and skill contract for the exact observations, submission filenames, mount hardware "
        "keys, and terminal feedback. Stay within the reset and wall-time budgets. "
        "Finish by describing the files you submitted and any remaining limitations."
    )
    command = ["/opt/venv/bin/python", "/opt/codesign/agent_entry.py", "/opt/codex", "exec",
               "--json", "--skip-git-repo-check", "--ignore-rules", "--sandbox", "danger-full-access",
               "--model", config.model, "-c", f'model_reasoning_effort="{config.reasoning_effort}"',
               "-C", "/work", prompt]
    # Do not use --ignore-user-config: it would disable the inherited provider.
    private_write(sandbox.private / "invocation.json", json.dumps({
        "started": datetime.now(timezone.utc).isoformat(), "model": config.model,
        "reasoning_effort": config.reasoning_effort, "wall_seconds": config.wall_seconds,
        "suite": config.suite, "layout": config.layout, "style": config.style,
        "robot_kind": config.robot_kind, "command": command, **auth.metadata(),
        "input_type": config.input_type,
        "controller_api": config.controller_api,
    }, indent=2) + "\n")
    events = _LogWriter(sandbox.private / "codex.jsonl", auth, on_progress)
    errors = _LogWriter(sandbox.private / "codex.stderr", auth)
    process = None
    readers: list[Thread] = []
    started = time.monotonic()
    reason = "launch_error"
    try:
        sandbox.environment["CODEX_HOME"] = "/home/agent/.codex"
        sandbox.environment["PATH"] = "/opt:/opt/venv/bin:/usr/bin:/bin"
        process = sandbox.popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        emit(on_progress, "design_started")
        for writer, source in ((events, process.stdout), (errors, process.stderr)):
            thread = Thread(target=writer.drain, args=(source,), daemon=True)
            thread.start()
            readers.append(thread)
        try:
            process.wait(timeout=config.wall_seconds)
            reason = "completed" if process.returncode == 0 else "agent_error"
        except subprocess.TimeoutExpired:
            reason = "wall_timeout"
        except KeyboardInterrupt:
            reason = "interrupted"
            raise
    finally:
        try:
            if process is not None:
                sandbox.stop(process)
            for thread in readers:
                thread.join()
            if process is not None:
                for stream in (process.stdout, process.stderr):
                    if stream is not None:
                        stream.close()
            result = SessionResult(process.returncode if process else None, reason, time.monotonic() - started)
            private_write(sandbox.private / "session.json", json.dumps({
                **asdict(result), "log_capture_failed": events.failed or errors.failed,
                "events_truncated": events.truncated, "stderr_truncated": errors.truncated,
            }, indent=2) + "\n")
            emit(on_progress, "design_finished", **asdict(result))
        finally:
            sandbox.environment.clear()
            sandbox.environment.update(previous_environment)
    if events.failed or errors.failed:
        raise RuntimeError("Codex exited but private log capture failed; inspect session.json")
    return result
