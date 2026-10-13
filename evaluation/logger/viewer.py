"""Browse recorded evaluations: python -m evaluation.logger [--log-dir .log]."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import mimetypes
from pathlib import Path
import re
from threading import Thread
from urllib.parse import parse_qs, quote, unquote, urlsplit

from evaluation.config import ROOT

ASSETS = ROOT / "controller/viewer/assets"


def read_json(path, default):
    try:
        return json.loads(path.read_text())
    except (FileNotFoundError, json.JSONDecodeError):
        return default


def read_events(path):
    if path.is_file():
        with path.open() as stream:
            for line in stream:
                try:
                    yield json.loads(line)
                except json.JSONDecodeError:
                    continue  # A running/interrupted recorder may have a partial final line.


def snapshot(directory, run_id):
    history, state, models = [], {}, {}
    outcome = None
    prefix = "/files/" + quote(run_id, safe="/") + "/"
    actor_key, actor_step = None, 0
    for event in read_events(directory / "events.jsonl"):
        state = event.pop("state", state)
        kind = event["event"]
        if event.get("model"):
            models[event.get("role", "model")] = event["model"]
        if kind == "environment":
            outcome = event
        if kind in {"observation", "action", "transition", "tool_running"}:
            continue
        if kind == "environment" and not event.get("reason"):
            continue
        for preview in event.get("previews", []):
            preview["url"] = prefix + quote(preview["path"], safe="/")
        if kind == "model_request" and event.get("role") == "actor":
            key = (event.get("plan_revision"), state.get("subgoal_index", 0))
            actor_step = actor_step + 1 if key == actor_key else 1
            actor_key = key
            event.update(subgoal_index=key[1], subgoal_step=actor_step)
        # Exact request images remain in conversation.jsonl; previews are used in the UI.
        event.pop("input", None)
        history.append(event)
    report = read_json(directory / "report.json", {})
    recording = read_json(directory / "recording.json", {"cameras": []})
    for camera in recording["cameras"]:
        camera["url"] = prefix + quote(camera["path"], safe="/")
    return dict(state=state, history=history, history_limit=len(history), models=models, images=[],
                activity="Recorded evaluation", outcome={**(outcome or {}), **report} or None,
                statistics=report.get("statistics", {}),
                config=read_json(directory / "config.json", {}), recording=recording,
                frames=list(read_events(directory / "frames.jsonl")), download_prefix=prefix)


class HistoryViewer:
    def __init__(self, directory=ROOT / ".log", *, host="127.0.0.1", port=8081):
        root = Path(directory).resolve()

        def resolve(relative):
            path = (root / relative).resolve()
            if not path.is_relative_to(root):
                raise ValueError("Path outside log root")
            return path

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):
                pass

            def do_GET(self):
                try:
                    self.serve()
                except (ValueError, FileNotFoundError, IsADirectoryError):
                    self.send_error(404)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def serve(self):
                url = urlsplit(self.path)
                if url.path == "/api/runs":
                    runs = []
                    for config in sorted(root.glob("*/*/*/*/config.json"), reverse=True):
                        if not config.resolve().is_relative_to(root):
                            continue
                        run_id = config.parent.relative_to(root).as_posix()
                        report = read_json(config.parent / "report.json", {})
                        runs.append(dict(id=run_id, reason=report.get("reason", "running / incomplete"),
                                         success=report.get("success")))
                    self.json(runs)
                elif url.path == "/api/run":
                    run_id = parse_qs(url.query).get("id", [""])[0]
                    directory = resolve(run_id)
                    if not (directory / "config.json").is_file():
                        raise FileNotFoundError()
                    self.json(snapshot(directory, run_id))
                elif url.path.startswith("/files/"):
                    self.file(resolve(unquote(url.path.removeprefix("/files/"))))
                elif url.path == "/":
                    html = (ASSETS / "index.html").read_text()
                    html = html.replace('</head>', '<link rel="stylesheet" href="/history.css">'
                                        '<script src="/history.js" defer></script></head>')
                    html = html.replace('<body>', '<body data-history="true">')
                    self.body(html.encode(), "text/html")
                elif url.path in {"/app.js", "/style.css", "/history.js", "/history.css"}:
                    assets = Path(__file__).with_name("assets") if url.path in {"/history.js", "/history.css"} else ASSETS
                    self.file(assets / url.path[1:])
                else:
                    self.send_error(404)

            def json(self, value):
                self.body(json.dumps(value).encode(), "application/json")

            def body(self, body, content_type):
                self.send_response(200)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.end_headers()
                self.wfile.write(body)

            def file(self, path):
                # Stream media and honor byte ranges so browser seeking works for large videos.
                with path.open("rb") as stream:
                    size = path.stat().st_size
                    start, end = 0, size - 1
                    requested = self.headers.get("Range")
                    if requested:
                        match = re.fullmatch(r"bytes=(\d*)-(\d*)", requested)
                        if not match or not any(match.groups()):
                            self.send_error(416)
                            return
                        left, right = match.groups()
                        if left:
                            start = int(left)
                            end = min(int(right), end) if right else end
                        else:
                            start = max(0, size - int(right))
                        if start > end or start >= size:
                            self.send_response(416)
                            self.send_header("Content-Range", f"bytes */{size}")
                            self.end_headers()
                            return
                    self.send_response(206 if requested else 200)
                    self.send_header("Content-Type", mimetypes.guess_type(path)[0] or "application/octet-stream")
                    self.send_header("Content-Length", str(max(0, end - start + 1)))
                    self.send_header("Accept-Ranges", "bytes")
                    self.send_header("X-Content-Type-Options", "nosniff")
                    if requested:
                        self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
                    self.end_headers()
                    stream.seek(start)
                    remaining = end - start + 1
                    while remaining > 0:
                        chunk = stream.read(min(remaining, 1024 * 1024))
                        if not chunk:
                            break
                        self.wfile.write(chunk)
                        remaining -= len(chunk)

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.url = f"http://{host}:{self.server.server_port}"
        self.thread = Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log-dir", type=Path, default=ROOT / ".log")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8081)
    args = parser.parse_args()
    with HistoryViewer(args.log_dir, host=args.host, port=args.port) as viewer:
        print("History viewer: " + viewer.url, flush=True)
        try:
            viewer.thread.join()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
