"""Host-owned HTTPS destination gate with optional authenticated HTTP CONNECT upstream."""

from __future__ import annotations

import base64
import json
import os
from pathlib import Path
import socket
import socketserver
from threading import Event, Lock, Thread
from typing import Any
from urllib.parse import unquote, urlsplit

from ..agent.entry import relay


class _UnixServer(socketserver.ThreadingMixIn, socketserver.UnixStreamServer):
    """Join handlers after their tracked sockets are revoked."""

    daemon_threads = False
    block_on_close = True

    def handle_error(self, request: Any, client_address: Any) -> None:
        """Do not let host networking exceptions print credential-bearing URLs."""


class InferenceGateway:
    """Own a scoped socket whose clients can select only trusted provider authorities."""

    def __init__(
        self, path: Path, destinations: frozenset[tuple[str, int]], *,
        upstream_proxy: str | None = None,
    ) -> None:
        self.path = path
        self.destinations = destinations
        self.proxy = urlsplit(upstream_proxy) if upstream_proxy else None
        try:
            if self.proxy is not None and (self.proxy.scheme != "http" or not self.proxy.hostname
                                           or self.proxy.path not in ("", "/")
                                           or self.proxy.query or self.proxy.fragment):
                raise ValueError
            if self.proxy is not None:
                self.proxy.port
        except ValueError:
            raise ValueError("Inference gateway requires an HTTP CONNECT upstream proxy URL") from None
        self.server: _UnixServer | None = None
        self.thread: Thread | None = None
        self.stopped = Event()
        self.lock = Lock()
        self.connections: set[socket.socket] = set()

    def _track(self, connection: socket.socket) -> None:
        """Register both ends of each tunnel so shutdown also interrupts active relays."""
        with self.lock:
            if self.stopped.is_set():
                connection.close()
                raise OSError("Gateway stopped")
            self.connections.add(connection)

    def _connect(self, host: str, port: int) -> socket.socket:
        """Connect directly or issue a bounded upstream CONNECT, retaining credentials here."""
        proxy = self.proxy
        endpoint = (host, port) if proxy is None else (proxy.hostname, proxy.port or 80)
        upstream = socket.create_connection(endpoint, timeout=10)
        try:
            self._track(upstream)
            if proxy is not None:
                headers = f"CONNECT {host}:{port} HTTP/1.1\r\nHost: {host}:{port}\r\n"
                if proxy.username is not None:
                    credentials = unquote(proxy.username) + ":" + unquote(proxy.password or "")
                    headers += "Proxy-Authorization: Basic " + base64.b64encode(credentials.encode()).decode() + "\r\n"
                upstream.sendall((headers + "\r\n").encode())
                response = bytearray()
                while not response.endswith(b"\r\n\r\n"):
                    byte = upstream.recv(1)
                    if not byte or len(response) >= 32768:
                        raise OSError("Invalid upstream proxy response")
                    response.extend(byte)
                status = response.split(b"\r\n", 1)[0].split()
                if len(status) < 2 or status[1] != b"200":
                    raise OSError("Upstream proxy rejected CONNECT")
            upstream.settimeout(30)
            return upstream
        except BaseException:
            with self.lock:
                self.connections.discard(upstream)
            upstream.close()
            raise

    def start(self) -> InferenceGateway:
        """Bind a Unix socket, including when the enclosing run path exceeds sun_path."""
        if self.server is not None or self.stopped.is_set():
            raise RuntimeError("Inference gateway cannot be started twice")
        owner = self

        class Handler(socketserver.StreamRequestHandler):
            def handle(self) -> None:
                upstream = None
                try:
                    owner._track(self.connection)
                    self.connection.settimeout(10)
                    line = self.rfile.readline(2049)
                    if len(line) > 2048 or not line.endswith(b"\n"):
                        raise ValueError
                    request = json.loads(line)
                    if not isinstance(request, dict) or set(request) != {"destination"}:
                        raise ValueError
                    authority = request["destination"]
                    if not isinstance(authority, str):
                        raise ValueError
                    # Exact authorities exclude userinfo, paths, alternate port syntax and suffix tricks.
                    targets = {f"{host}:{port}": (host, port) for host, port in owner.destinations}
                    if authority not in targets:
                        raise ValueError
                    upstream = owner._connect(*targets[authority])
                    self.connection.sendall(b"1")
                    self.connection.settimeout(30)
                    relay(self.connection, upstream)
                except (OSError, ValueError, TypeError, RecursionError):
                    try:
                        self.connection.sendall(b"0")
                    except OSError:
                        pass
                finally:
                    with owner.lock:
                        owner.connections.discard(self.connection)
                        if upstream is not None:
                            owner.connections.discard(upstream)
                    if upstream is not None:
                        upstream.close()

        descriptor = os.open(self.path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            self.server = _UnixServer(f"/proc/self/fd/{descriptor}/{self.path.name}", Handler)
        finally:
            os.close(descriptor)
        try:
            self.path.chmod(0o600)
            self.thread = Thread(target=self.server.serve_forever, kwargs={"poll_interval": .05}, daemon=True)
            self.thread.start()
        except BaseException:
            self.server.server_close()
            self.server = None
            self.path.unlink(missing_ok=True)
            raise
        return self

    def close(self) -> None:
        """Stop accepting requests, shut down all tunnels, and remove the endpoint."""
        self.stopped.set()
        if self.server is None:
            return
        self.server.shutdown()
        with self.lock:
            connections = tuple(self.connections)
        for connection in connections:
            try:
                connection.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        self.server.server_close()
        if self.thread is not None:
            self.thread.join()
        self.path.unlink(missing_ok=True)
        self.server = None

    def __enter__(self) -> InferenceGateway:
        return self.start()

    def __exit__(self, exc_type: Any, exc: Any, traceback: Any) -> None:
        self.close()
