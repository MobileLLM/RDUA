"""Serve the local catalogue with a small standard-library HTTP server."""

from __future__ import annotations

import argparse
from concurrent.futures import Future, ThreadPoolExecutor
import gzip
import json
import mimetypes
from pathlib import Path
import re
from threading import Lock
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
from urllib.parse import unquote, urlsplit
from uuid import uuid4

from .catalog import TASK_ROOT, WORKSPACE_ROOT, discover_catalogue, select_scene, yaml_sources
from .robot_designs import (DEFAULT_ROBOT_DIR, candidate_directory, candidate_sources, demo_path,
                            design_logs, discover_designs)
from .scenes import CACHE_ROOT, SceneBuilder


STATIC_ROOT = Path(__file__).with_name("static")


class CatalogueServer(ThreadingHTTPServer):
    """Serve catalogue assets while serializing expensive native scene work."""

    daemon_threads = True

    def __init__(self, address: tuple[str, int], width: int, robot_dir: Path = DEFAULT_ROBOT_DIR) -> None:
        """Create a bounded scene queue and the HTTP request handler."""
        self.robot_dir = robot_dir.expanduser().resolve()
        self.builder = SceneBuilder(width)
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="catalogue-render")
        self.jobs: dict[str, Future] = {}
        self.pending: dict[str, str] = {}
        self.jobs_lock = Lock()
        self.catalogue_lock = Lock()
        self.catalogue_stamp: tuple = ()
        self.catalogue: dict[str, Any] | None = None
        super().__init__(address, CatalogueHandler)

    def get_catalogue(self) -> dict[str, Any]:
        """Reuse discovery until a layout, style, task, or robot design result changes."""
        directories = [*WORKSPACE_ROOT.glob("*/layouts"), *WORKSPACE_ROOT.glob("*/styles"),
                       *(path for path in TASK_ROOT.iterdir() if path.is_dir())]
        sources = sorted(path for directory in directories for path in yaml_sources(directory))
        sources.extend(sorted(TASK_ROOT.glob("*/suite.json")))
        logs = design_logs(self.robot_dir)
        sources.extend(logs)
        sources.extend(log.with_name("report.json") for log in logs if log.with_name("report.json").is_file())
        sources.extend(video for log in logs for video in sorted(log.with_name("demo").glob("*.mp4")))
        sources.extend(path for log in logs
                       for path in candidate_sources(log.parent.parent if log.parent.name == "result" else log.parent))
        metadata = [(path, path.stat()) for path in sources]
        stamp = tuple((path, stat.st_mtime_ns, stat.st_size) for path, stat in metadata)
        with self.catalogue_lock:
            if self.catalogue is None or stamp != self.catalogue_stamp:
                catalogue = discover_catalogue()
                discover_designs(catalogue, self.robot_dir)
                self.catalogue = catalogue
                self.catalogue_stamp = stamp
            return self.catalogue

    def submit(self, selection: dict[str, Any], *, preview_only: bool = False) -> dict[str, Any]:
        """Return cached artifacts immediately and deduplicate native work for cache misses."""
        resolved = select_scene(self.get_catalogue(), selection)
        entry, layout, style, task = resolved
        design = None
        if selection.get("sample"):
            if task or preview_only:
                raise ValueError("Robot samples require an interactive workspace scene")
            design = next((item for item in entry["robot_designs"]
                           if (not selection.get("source") or item["source"] == selection["source"])
                           and (item["layout"], item["style"], item["id"], item["suite"], item["kind"])
                           == (layout, style, selection["sample"], selection.get("suite"),
                               selection.get("kind", "robots"))), None)
            if design is None:
                raise ValueError("Unknown robot sample for this layout and style")
            candidate_id = selection.get("candidate") or "final"
            directory = candidate_directory(design, candidate_id)
            design = {**design, "directory": str(directory), "candidate_id": candidate_id}
        cached = self.builder.cached(*resolved, include_viewer=not preview_only, design=design)
        if cached is not None:
            return {"scene": cached}
        previews = None if design else self.builder.cached(*resolved, include_viewer=False)
        key = json.dumps([entry["id"], layout, style, task and f"{task['suite']}/{task['id']}",
                          design and [design["directory"], design["candidate_id"]],
                          preview_only])
        with self.jobs_lock:
            existing = self.pending.get(key)
            if existing and not self.jobs[existing].done():
                return {"job": existing, "previews": previews}
            if sum(not future.done() for future in self.jobs.values()) >= 64:
                raise ValueError("The render queue is full; retry shortly")
            for job_id in list(self.jobs):
                if len(self.jobs) < 128:
                    break
                if self.jobs[job_id].done():
                    del self.jobs[job_id]
            self.pending = {key: value for key, value in self.pending.items() if value in self.jobs}
            job_id = uuid4().hex
            self.jobs[job_id] = self.worker.submit(self.builder.build, *resolved, include_viewer=not preview_only, design=design)
            self.pending[key] = job_id
            return {"job": job_id, "previews": previews}

    def server_close(self) -> None:
        """Finish native work and close the serializer before releasing the HTTP socket."""
        self.worker.shutdown(wait=True, cancel_futures=True)
        self.builder.close()
        super().server_close()


class CatalogueHandler(BaseHTTPRequestHandler):
    """Expose discovery, asynchronous scene selection, previews, demos, and Viser HTML."""

    server: CatalogueServer

    def respond(self, status: int, body: bytes, content_type: str, *, etag: str | None = None) -> None:
        """Return cache validators and compress text assets accepted by the browser."""
        accepts_gzip = False
        for encoding in self.headers.get("Accept-Encoding", "").split(","):
            coding, *parameters = encoding.strip().split(";")
            if coding != "gzip":
                continue
            try:
                quality = next((float(parameter.strip()[2:]) for parameter in parameters
                                if parameter.strip().startswith("q=")), 1.0)
                accepts_gzip = quality > 0
            except ValueError:
                pass
        compressed = status == 200 and len(body) > 1024 and (
            content_type.startswith("text/") or "javascript" in content_type or "json" in content_type
        ) and accepts_gzip
        if compressed:
            body = gzip.compress(body, compresslevel=5, mtime=0)
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        if status != 304:
            self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Vary", "Accept-Encoding")
        if etag:
            self.send_header("ETag", etag)
        if compressed:
            self.send_header("Content-Encoding", "gzip")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        try:
            if self.command != "HEAD":
                self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def respond_json(self, status: int, value: Any) -> None:
        """Encode a JSON API response without exposing arbitrary object types."""
        self.respond(status, json.dumps(value).encode(), "application/json; charset=utf-8")

    def serve_file(self, root: Path, relative: str, suffix: str | None = None) -> None:
        """Serve only regular files contained by an explicitly permitted directory."""
        path = (root / relative).resolve()
        if not path.is_relative_to(root.resolve()) or not path.is_file() or (suffix and path.suffix != suffix):
            self.respond_json(404, {"error": "File not found"})
            return
        stat = path.stat()
        etag = f'W/"{stat.st_mtime_ns:x}-{stat.st_size:x}"'
        content_type = mimetypes.guess_type(path.name)[0] or "application/octet-stream"
        if self.headers.get("If-None-Match") == etag:
            self.respond(304, b"", content_type, etag=etag)
            return
        self.respond(200, path.read_bytes(), content_type, etag=etag)

    def serve_demo(self, url_path: str) -> None:
        """Stream full or partial video responses so players can seek without downloading the demo."""
        parts = url_path.removeprefix("/demos/").split("/")
        if url_path.startswith("/robot-demos/"):
            path = (self.server.robot_dir / url_path.removeprefix("/robot-demos/")).resolve()
            if (not path.is_relative_to(self.server.robot_dir) or path.parent.name != "demo"
                    or path.suffix != ".mp4" or not path.is_file()):
                path = None
        elif len(parts) == 5:
            suite, kind, variant, sample, filename = parts
            path = demo_path(suite, variant, sample, filename, kind=kind, robot_dir=self.server.robot_dir)
        else:
            path = demo_path(*parts, robot_dir=self.server.robot_dir) if len(parts) == 4 else None
        if path is None:
            self.respond_json(404, {"error": "Demo not found"})
            return
        stat = path.stat()
        size = stat.st_size
        etag = f'W/"{stat.st_mtime_ns:x}-{size:x}"'
        if self.headers.get("If-None-Match") == etag:
            self.respond(304, b"", "video/mp4", etag=etag)
            return

        start, end = 0, size - 1
        byte_range = self.headers.get("Range") if self.command == "GET" else None
        if byte_range:
            match = re.fullmatch(r"bytes=([0-9]{0,20})-([0-9]{0,20})", byte_range)
            if match and match[1]:
                start = int(match[1])
                end = min(end, int(match[2])) if match[2] else end
            elif match and match[2]:
                start = max(0, size - int(match[2]))
            else:
                start = size
            if start > end:
                self.send_response(416)
                self.send_header("Content-Range", f"bytes */{size}")
                self.send_header("Content-Length", "0")
                self.end_headers()
                return

        remaining = end - start + 1
        self.send_response(206 if byte_range else 200)
        self.send_header("Content-Type", "video/mp4")
        self.send_header("Accept-Ranges", "bytes")
        self.send_header("Content-Length", str(remaining))
        self.send_header("Cache-Control", "no-cache")
        self.send_header("ETag", etag)
        self.send_header("X-Content-Type-Options", "nosniff")
        if byte_range:
            self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
        self.end_headers()
        if self.command == "HEAD":
            return
        try:
            with path.open("rb") as video:
                video.seek(start)
                while remaining and (chunk := video.read(min(remaining, 64 * 1024))):
                    self.wfile.write(chunk)
                    remaining -= len(chunk)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_HEAD(self) -> None:
        """Allow media clients to check the size and type of a demo."""
        path = unquote(urlsplit(self.path).path)
        if path.startswith(("/demos/", "/robot-demos/")):
            self.serve_demo(path)
        else:
            self.respond_json(404, {"error": "Not found"})

    def do_GET(self) -> None:
        """Route read requests to the catalogue API and narrowly scoped asset roots."""
        path = unquote(urlsplit(self.path).path)
        if path == "/api/catalogue":
            self.respond_json(200, self.server.get_catalogue())
        elif path.startswith("/api/jobs/"):
            with self.server.jobs_lock:
                future = self.server.jobs.get(path.rsplit("/", 1)[1])
            if future is None:
                self.respond_json(404, {"error": "Unknown render job"})
            elif not future.done():
                self.respond_json(200, {"state": "pending"})
            else:
                try:
                    self.respond_json(200, {"state": "ready", "scene": future.result()})
                except Exception as exc:
                    self.respond_json(200, {"state": "error", "error": str(exc)})
        elif path.startswith("/scenes/"):
            self.serve_file(CACHE_ROOT, path.removeprefix("/scenes/"), ".html")
        elif path.startswith(("/demos/", "/robot-demos/")):
            self.serve_demo(path)
        elif path.startswith("/previews/"):
            parts = path.strip("/").split("/")
            if len(parts) != 4 or parts[1] not in {"workspace", "task"} or parts[2] in {".", ".."}:
                self.respond_json(404, {"error": "Preview not found"})
                return
            root = WORKSPACE_ROOT if parts[1] == "workspace" else TASK_ROOT
            self.serve_file(root / parts[2] / "preview", parts[3], ".png")
        elif path in {"/", "/index.html", "/app.js", "/styles.css", "/favicon.svg"}:
            self.serve_file(STATIC_ROOT, "index.html" if path == "/" else path.lstrip("/"))
        else:
            self.respond_json(404, {"error": "Not found"})

    def do_POST(self) -> None:
        """Queue a validated scene selection without blocking other HTTP requests."""
        if self.path != "/api/scene":
            self.respond_json(404, {"error": "Not found"})
            return
        try:
            origin = self.headers.get("Origin")
            if origin and urlsplit(origin).netloc != self.headers.get("Host"):
                self.respond_json(403, {"error": "Use the catalogue's own origin"})
                return
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 16384:
                raise ValueError("Expected a small JSON scene selection")
            selection = json.loads(self.rfile.read(length))
            if not isinstance(selection, dict):
                raise ValueError("Expected a JSON scene selection")
            preview_only = selection.pop("preview_only", False)
            if not isinstance(preview_only, bool) or any(not isinstance(value, (str, type(None))) for value in selection.values()):
                raise ValueError("Scene selections must contain string IDs")
            result = self.server.submit(selection, preview_only=preview_only)
            self.respond_json(200 if "scene" in result else 202, result)
        except (ValueError, KeyError) as exc:
            self.respond_json(400, {"error": str(exc)})

    def log_message(self, format: str, *args: Any) -> None:
        """Keep successful asset polling quiet and preserve error diagnostics."""
        if args and str(args[1]).startswith(("4", "5")):
            super().log_message(format, *args)


def main() -> None:
    """Launch the repository-local catalogue on a configurable interface and port."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--preview-width", type=int, default=960)
    parser.add_argument("--robot-dir", type=Path, default=DEFAULT_ROBOT_DIR,
                        help=f"Root containing saved robot runs (default: {DEFAULT_ROBOT_DIR})")
    args = parser.parse_args()
    if not 0 <= args.port <= 65535 or not 64 <= args.preview_width <= 4096:
        parser.error("port must be 0–65535 and preview width must be 64–4096")
    robot_dir = args.robot_dir.expanduser().resolve()
    if not robot_dir.is_dir():
        parser.error(f"robot directory does not exist or is not a directory: {robot_dir}")
    with CatalogueServer((args.host, args.port), args.preview_width, robot_dir) as server:
        print(f"Workspace catalogue: http://{args.host}:{server.server_port}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
