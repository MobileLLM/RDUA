"""Host adapter for bounded, timed observation/action exchange with an offline worker."""

from __future__ import annotations

import io
import os
from pathlib import Path
import select
import subprocess
from threading import Event, Thread
import time
from typing import Any

from byorobotsim.controller import BaseController

from ..protocol.wire import MAX_MESSAGE_BYTES, receive, send
from ..sandbox import Sandbox


class IsolatedController(BaseController):
    """Own a fresh namespace with read-only final artifacts and no service or credential mounts."""

    def __init__(
        self, context: dict[str, Any], root: Path, frozen: Path, task: str, timeout: float, stderr: Path,
        *, cancelled: Event | None = None,
    ) -> None:
        """Launch one credential-free worker and immediately begin bounded stderr capture."""
        super().__init__(context)
        self.timeout = timeout
        self.cancelled = cancelled
        self.first = True
        self.buffer = bytearray()
        self.process: subprocess.Popen | None = None
        self.reader: Thread | None = None
        self.log_failed = False
        self.log_truncated = False
        work_files = None
        if context.get("input_type") == "rgbd":
            work_files = ["mount.yaml", f"controllers/{task}.py"]
            work_files += [path.name for path in sorted(frozen.glob("robot*.yaml"))]
        self.sandbox = Sandbox(root, writable_work=False, work_dir=frozen,
                               work_files=work_files,
                               environment={"PYTHONHASHSEED": str(context["episode_seed"] % (2**32))})
        try:
            self.process = self.sandbox.popen(
                ["/opt/venv/bin/python", "/opt/codesign/controller_worker.py", f"/work/controllers/{task}.py"],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            )
            self.reader = Thread(target=self._drain, args=(stderr,), daemon=True)
            self.reader.start()
            os.set_blocking(self.process.stdin.fileno(), False)
            os.set_blocking(self.process.stdout.fileno(), False)
        except BaseException:
            self.close()
            raise

    def _drain(self, path: Path) -> None:
        """Bound private diagnostics while continuously draining to avoid a full stderr pipe."""
        written = 0
        destination = None
        try:
            descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
            destination = os.fdopen(descriptor, "wb")
        except OSError:
            self.log_failed = True
        try:
            while block := self.process.stderr.read(65536):
                retained = block[:max(0, 1_000_000 - written)]
                self.log_truncated |= len(retained) < len(block)
                if destination is not None:
                    try:
                        destination.write(retained)
                        destination.flush()
                    except OSError:
                        self.log_failed = True
                        try:
                            destination.close()
                        except OSError:
                            pass
                        destination = None
                written += len(retained)
        finally:
            if destination is not None:
                try:
                    destination.close()
                except OSError:
                    self.log_failed = True

    def control(self, obs: Any) -> Any:
        """Bound serialization, pipe writes and reads, including first-call import and initialization."""
        deadline = time.monotonic() + self.timeout
        request = {"observation": obs}
        if self.first:
            request["context"] = self.context
            self.first = False
        stream = io.BytesIO()
        send(stream, request)
        pending = memoryview(stream.getvalue())
        if self.process is None:
            raise RuntimeError("Controller worker is closed")
        while pending or b"\n" not in self.buffer:
            if self.cancelled is not None and self.cancelled.is_set():
                raise KeyboardInterrupt
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("Controller exceeded its per-request wall limit")
            readable, writable, _ = select.select(
                [self.process.stdout], [self.process.stdin] if pending else [], [],
                min(remaining, 0.1) if self.cancelled is not None else remaining,
            )
            if writable:
                try:
                    count = os.write(self.process.stdin.fileno(), pending[:65536])
                    pending = pending[count:]
                except BlockingIOError:
                    pass
            if readable:
                try:
                    block = os.read(self.process.stdout.fileno(), 65536)
                except BlockingIOError:
                    continue
                if not block:
                    raise RuntimeError("Controller worker exited; inspect its private stderr")
                self.buffer.extend(block)
                if len(self.buffer) > MAX_MESSAGE_BYTES:
                    raise ValueError("Controller response exceeded the protocol byte limit")
        line, _, rest = self.buffer.partition(b"\n")
        self.buffer = bytearray(rest)
        reply = receive(io.BytesIO(line + b"\n"))
        if not isinstance(reply, dict) or set(reply) != {"action"} or not isinstance(reply["action"], dict):
            raise ValueError("Controller response must contain one action mapping")
        return reply["action"]

    def close(self) -> None:
        """Destroy the worker namespace, drain diagnostics, and close every pipe on all exit paths."""
        try:
            if self.process is not None:
                self.sandbox.stop(self.process)
            if self.reader is not None:
                self.reader.join()
            if self.process is not None:
                for stream in (self.process.stdin, self.process.stdout, self.process.stderr):
                    if stream is not None:
                        stream.close()
        finally:
            self.sandbox.close()
            self.process = None
