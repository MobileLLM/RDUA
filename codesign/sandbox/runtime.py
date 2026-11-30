"""Bubblewrap filesystem isolation and ownership of sandbox processes."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
import os
from pathlib import Path, PurePosixPath
import shutil
import signal
import stat
import subprocess
import sys
from typing import Any


class Sandbox:
    """Own one isolated workspace, explicit mounts, environment, and child processes."""

    def __init__(
        self, root: Path, *, writable_work: bool = True,
        work_dir: Path | None = None,
        work_files: Sequence[str] | None = None,
        environment: Mapping[str, str] | None = None,
    ) -> None:
        """Describe a sandbox without creating files or inheriting host environment values."""
        self.root = Path(root).absolute()
        self.public = self.root / "public"
        self.work = Path(work_dir).absolute() if work_dir is not None else self.root / "work"
        self.private = self.root / "private"
        self.sockets = self.root / "sockets"
        self.agent_state = self.root / "agent-state"
        self.writable_work = writable_work
        if work_files is not None and writable_work:
            raise ValueError("A file-allowlisted work directory must be read-only")
        self.work_files = None if work_files is None else tuple(work_files)
        self.environment = {
            "HOME": "/home/agent", "PATH": "/opt/venv/bin:/usr/bin:/bin", "LANG": "C.UTF-8", "PWD": "/work",
            "PYTHONPATH": "/opt/codesign/sdk:/opt/codesign", "PYTHONDONTWRITEBYTECODE": "1",
            "PYTHONHASHSEED": "0", "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1",
            **(environment or {}),
        }
        self._mounts: dict[str, tuple[Path, bool, bool]] = {}
        self._processes: set[subprocess.Popen] = set()
        self._owns_root = False
        self._closed = False

    def prepare(self) -> None:
        """Reserve a fresh private sandbox tree, leaving assignment-specific files to the caller."""
        self._require_open()
        self.root.mkdir(mode=0o700)
        self._owns_root = True
        for directory in (self.public, self.work, self.private, self.sockets, self.agent_state):
            directory.mkdir(mode=0o700)

    def _require_open(self) -> None:
        """Reject operations after runtime cleanup."""
        if self._closed:
            raise RuntimeError("Sandbox is closed")

    def mount(self, source: Path, target: str, *, writable: bool = False) -> None:
        """Register an explicit host file or directory outside the standard sandbox mounts."""
        self._add_mount(source, target, writable=writable, socket=False)

    def expose_socket(self, source: Path, target: str = "/run/codesign/simulator.sock") -> None:
        """Expose exactly one existing Unix endpoint without exposing its host directory."""
        self._add_mount(source, target, writable=False, socket=True)

    def _add_mount(self, source: Path, target: str, *, writable: bool, socket: bool) -> None:
        """Validate mount destinations and freeze mount configuration while processes run."""
        self._require_open()
        if any(process.poll() is None for process in self._processes):
            raise RuntimeError("Cannot change mounts while sandbox processes are running")
        destination = PurePosixPath(target)
        if not destination.is_absolute() or ".." in destination.parts or str(destination) != target:
            raise ValueError("Sandbox mount target must be a normalized absolute path")
        protected = ("/usr", "/bin", "/sbin", "/lib", "/lib64", "/etc", "/opt/venv",
                     "/opt/codesign", "/work", "/proc", "/dev", "/tmp", str(Path(sys.base_prefix).resolve()))
        for existing in (*protected, *self._mounts):
            path = PurePosixPath(existing)
            if destination.is_relative_to(path) or path.is_relative_to(destination):
                raise ValueError(f"Sandbox mount overlaps an existing mount: {target}")
        path = Path(source).absolute()
        self._check_source(path, socket=socket)
        self._mounts[target] = (path, writable, socket)

    @staticmethod
    def _check_source(source: Path, *, socket: bool) -> None:
        """Require an existing non-symlink mount with the expected endpoint type."""
        if source.is_symlink():
            raise ValueError(f"Cannot mount a symlink: {source}")
        mode = source.stat().st_mode
        if socket and not stat.S_ISSOCK(mode):
            raise ValueError("Endpoint must be an existing Unix socket")
        if not socket and not (stat.S_ISDIR(mode) or stat.S_ISREG(mode)):
            raise ValueError("Mount source must be a file or directory")

    def _command(self, command: Sequence[str]) -> list[str]:
        """Build a Bubblewrap invocation from this sandbox's explicit mounts and environment."""
        self._require_open()
        executable = shutil.which("bwrap")
        if sys.platform != "linux" or executable is None:
            raise RuntimeError("Linux Bubblewrap is required; sandbox isolation is unavailable")
        if not self.public.is_dir() or not self.work.is_dir():
            raise ValueError("Public inputs and work directory must exist before sandbox launch")
        if not command:
            raise ValueError("Sandbox command must not be empty")
        args = [executable, "--unshare-all", "--die-with-parent", "--new-session", "--cap-drop", "ALL"]
        for name in ("/usr", "/bin", "/sbin", "/lib", "/lib64"):
            if Path(name).exists():
                args += ["--ro-bind", name, name]
        args += ["--dir", "/etc"]
        for name in ("/etc/ld.so.cache", "/etc/ssl/certs", "/etc/hosts", "/etc/nsswitch.conf"):
            if Path(name).exists():
                args += ["--ro-bind", name, name]
        runtime = Path(sys.base_prefix).resolve()
        args += [
            "--ro-bind", str(runtime), str(runtime),
            "--ro-bind", str(Path(sys.prefix).resolve()), "/opt/venv",
            "--ro-bind", str(self.public.resolve()), "/opt/codesign",
        ]
        if self.work_files is None:
            args += ["--bind" if self.writable_work else "--ro-bind", str(self.work.resolve()), "/work"]
        else:
            # Final reports and videos share the result directory with submissions.
            # Bind only submitted files, so earlier scoring metrics never reach a worker.
            args += ["--tmpfs", "/work"]
            for name in self.work_files:
                relative = PurePosixPath(name)
                if (relative.is_absolute() or ".." in relative.parts or str(relative) != name
                        or name in {"", "."}):
                    raise ValueError("Worker file paths must be normalized relative paths")
                source = self.work / name
                if (any(path.is_symlink() for path in (source, *source.parents))
                        or not source.is_file()):
                    raise ValueError("Worker files must be regular submission files without symlinks")
                args += ["--ro-bind", str(source), f"/work/{name}"]
            args += ["--remount-ro", "/work"]
        args += ["--proc", "/proc", "--dev", "/dev", "--tmpfs", "/tmp",
                 "--dir", "/home/agent", "--dir", "/run/codesign", "--clearenv"]
        # uv's interpreter symlink can use a second absolute path for the same runtime.
        interpreter = Path(sys.prefix) / "bin/python"
        aliases = {runtime}
        while interpreter.is_symlink():
            target = interpreter.readlink()
            if target.is_absolute() and target.parent.parent not in aliases:
                prefix = target.parent.parent
                args += ["--ro-bind", str(runtime), str(prefix)]
                aliases.add(prefix)
            interpreter = target if target.is_absolute() else interpreter.parent / target
        for target, (source, writable, is_socket) in self._mounts.items():
            self._check_source(source, socket=is_socket)
            args += ["--bind" if writable else "--ro-bind", str(source.resolve()), target]
        for name, value in self.environment.items():
            args += ["--setenv", name, value]
        return args + ["--chdir", "/work", "--", *command]

    def popen(self, command: Sequence[str], **kwargs: Any) -> subprocess.Popen:
        """Start and register a process with a clean host environment and its own process group."""
        if {"env", "shell", "start_new_session", "preexec_fn"} & kwargs.keys():
            raise ValueError("Sandbox controls the process environment and session")
        process = subprocess.Popen(
            self._command(command), env={"PATH": os.defpath}, start_new_session=True, **kwargs,
        )
        self._processes.add(process)
        return process

    @staticmethod
    def _stop(process: subprocess.Popen) -> None:
        """Terminate a sandbox process group and reap the direct child, escalating when needed."""
        # Exiting Bubblewrap destroys its PID namespace, including remaining descendants.
        # Do not signal the PID of an already reaped process; the host may have reused it.
        if process.poll() is not None:
            return
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            process.wait()

    def stop(self, process: subprocess.Popen) -> None:
        """Stop an owned process before draining and closing its captured streams."""
        if process not in self._processes:
            raise ValueError("Process is not owned by this sandbox")
        self._stop(process)
        self._processes.discard(process)

    def run(
        self, command: Sequence[str], *, timeout: float | None = None,
        capture_output: bool = False, check: bool = True, **kwargs: Any,
    ) -> subprocess.CompletedProcess:
        """Run a command and clean up its process group on completion, timeout, or interruption."""
        if capture_output:
            if "stdout" in kwargs or "stderr" in kwargs:
                raise ValueError("capture_output cannot be combined with stdout or stderr")
            kwargs.update(stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        process = self.popen(command, **kwargs)
        try:
            stdout, stderr = process.communicate(timeout=timeout)
            result = subprocess.CompletedProcess(list(command), process.returncode, stdout, stderr)
            if check:
                result.check_returncode()
            return result
        finally:
            self._stop(process)
            self._processes.discard(process)
            for stream in (process.stdin, process.stdout, process.stderr):
                if stream is not None:
                    stream.close()

    def verify(
        self, *, imports: Sequence[str] = (), forbidden_imports: Sequence[str] = (),
        hidden_paths: Sequence[Path] = (),
    ) -> None:
        """Probe isolation and caller-selected runtime imports without starting external services."""
        script = f"""import importlib, importlib.util, os, pathlib, socket, uuid
for name in {tuple(imports)!r}:
    importlib.import_module(name)
for name in {tuple(forbidden_imports)!r}:
    assert importlib.util.find_spec(name) is None, name
for name in {tuple(str(path.absolute()) for path in (self.root, *hidden_paths))!r}:
    assert not pathlib.Path(name).exists(), 'host path is visible: ' + name
assert set(os.environ) <= set({tuple(self.environment)!r}), 'unexpected inherited environment'
filename = '.isolation-' + uuid.uuid4().hex
for directory, writable in (('/work', {self.writable_work!r}), ('/opt/codesign', False)):
    path = pathlib.Path(directory) / filename
    try:
        path.write_text('probe')
    except OSError:
        assert not writable, 'work is not writable'
    else:
        path.unlink()
        assert writable, directory + ' is writable'
with socket.socket() as connection:
    connection.settimeout(.3)
    try:
        connection.connect(('1.1.1.1', 443))
    except OSError:
        pass
    else:
        raise AssertionError('direct networking is available')
print('Sandbox isolation verified: runtime imports, filesystem permissions, hidden host files, blocked network.')
"""
        try:
            result = self.run(["/opt/venv/bin/python", "-c", script],
                              capture_output=True, text=True, timeout=60, check=False)
        except subprocess.TimeoutExpired as exc:
            raise RuntimeError("Sandbox isolation probe timed out") from exc
        if result.returncode:
            raise RuntimeError(f"Sandbox isolation probe failed: {result.stderr.strip()}")
        print(result.stdout.strip(), flush=True)

    def close(self) -> None:
        """Stop owned processes and remove credentials, retaining work and diagnostics."""
        try:
            for process in tuple(self._processes):
                self._stop(process)
                self._processes.discard(process)
                for stream in (process.stdin, process.stdout, process.stderr):
                    if stream is not None:
                        stream.close()
        finally:
            self._mounts.clear()
            self._closed = True
            if self._owns_root:
                try:
                    shutil.rmtree(self.agent_state)
                except FileNotFoundError:
                    pass

    def __enter__(self) -> Sandbox:
        """Enter a scope that will always release sandbox processes."""
        self._require_open()
        return self

    def __exit__(self, exc_type: Any, exc: Any, traceback: Any) -> None:
        """Clean up runtime resources on normal exit, failure, or interruption."""
        self.close()
