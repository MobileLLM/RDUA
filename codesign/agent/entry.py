"""Standalone sandbox-local CONNECT bridge and child entry point (stdlib only)."""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import select
import socket
import subprocess
import sys
from threading import Thread


def relay(left: socket.socket, right: socket.socket) -> None:
    """Relay bounded chunks, yielding on closure or socket shutdown."""
    try:
        while True:
            readable, _, _ = select.select((left, right), (), (), 1)
            for source in readable:
                data = source.recv(65536)
                if not data:
                    return
                (right if source is left else left).sendall(data)
    except (OSError, ValueError):
        return


class Proxy(BaseHTTPRequestHandler):
    """Forward CONNECT authority to the host; all other HTTP methods are rejected."""

    def do_CONNECT(self) -> None:
        """Open one destination-checked opaque tunnel without logging request details."""
        if len(self.path) > 1024:
            self.send_error(403)
            return
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as upstream:
                upstream.settimeout(25)
                upstream.connect("/run/codesign/inference.sock")
                upstream.sendall(json.dumps({"destination": self.path}).encode() + b"\n")
                if upstream.recv(1) != b"1":
                    self.send_error(403)
                    return
                self.send_response(200, "Connection Established")
                self.end_headers()
                self.connection.settimeout(30)
                upstream.settimeout(30)
                relay(self.connection, upstream)
        except OSError:
            self.close_connection = True

    def log_message(self, format: str, *args: object) -> None:
        """Suppress request paths and proxy diagnostics in the Codex event stream."""


def main() -> int:
    """Keep the proxy in the same isolated network namespace as one child process."""
    proxy = ThreadingHTTPServer(("127.0.0.1", 0), Proxy)
    proxy.daemon_threads = True
    thread = Thread(target=proxy.serve_forever, kwargs={"poll_interval": .05}, daemon=True)
    thread.start()
    endpoint = f"http://127.0.0.1:{proxy.server_port}"
    env = dict(os.environ)
    credentials = Path(os.environ["CODEX_HOME"]) / "credential-env.json"
    if credentials.exists():
        env.update(json.loads(credentials.read_text(encoding="utf-8")))
    for name in ("HTTPS_PROXY", "HTTP_PROXY", "ALL_PROXY", "https_proxy", "http_proxy", "all_proxy"):
        env[name] = endpoint
    env.update(NO_PROXY="localhost,127.0.0.1", no_proxy="localhost,127.0.0.1")
    try:
        return subprocess.call(sys.argv[1:], env=env, stdin=subprocess.DEVNULL)
    finally:
        proxy.shutdown()
        proxy.server_close()
        thread.join()


if __name__ == "__main__":
    raise SystemExit(main())
