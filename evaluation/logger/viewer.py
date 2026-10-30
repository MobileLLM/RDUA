"""Browse recorded evaluations: python -m evaluation.logger [--log-dir .log]."""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import mimetypes
from pathlib import Path
import re
from threading import Thread
from urllib.parse import parse_qs, quote, unquote, urlsplit

import yaml

from evaluation.configs.loader import ROOT

ASSETS = ROOT / "utils/viewer/assets"
BATCH_BENCHMARKS = {"libero-pro", "byorobotsim"}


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


def batch_statistics(episodes):
    completed = [episode for episode in episodes if episode["success"] is not None]
    successes = sum(episode["success"] for episode in completed)
    return dict(total=len(episodes), completed=len(completed), successes=successes,
                errors=sum(bool(episode.get("error")) for episode in episodes),
                pending=len(episodes) - len(completed),
                success_rate=successes / len(completed) if completed else None)


def batch_snapshot(root, directory, benchmark):
    """Join planned jobs, batch results and recordings using portable job paths.

    Stored absolute paths may refer to another machine. Discover recordings under
    each job instead, and keep failed jobs without recordings in the denominator.
    """
    jobs = {}
    for entry in read_json(directory / "manifest.json", []):
        jobs[entry["episode"]] = {}
    for result in read_json(directory / "results.json", []):
        if benchmark == "libero-pro":
            label = (f"libero_{result['suite']}_{result['variant']}/{result['task']}/"
                     f"seed_{result.get('seed', 0)}")
        else:
            label = result["episode"]
        jobs[label] = result
    pattern = "*/*/seed_*/eval_config.yaml" if benchmark == "libero-pro" else "*/*/*/*/*/seed_*/eval_config.yaml"
    for path in directory.glob(pattern):
        jobs.setdefault(path.parent.relative_to(directory).as_posix(), {})
    episodes = []
    for label, result in sorted(jobs.items()):
        job = (directory / label).resolve()
        if not job.is_relative_to(directory) or not job.is_relative_to(root):
            continue
        parts = label.split("/")
        if len(parts) != (3 if benchmark == "libero-pro" else 6):
            continue
        configs = sorted(path for path in job.glob("runs/*/*/*/*/config.json")
                         if path.resolve().is_relative_to(job))
        recording = configs[-1].parent if configs else None
        report = read_json(recording / "report.json", {}) if recording else {}
        environment = read_json(recording / "config.json", {}).get("environment", {}) if recording else {}
        config_path = job / "eval_config.yaml"
        if not environment and config_path.is_file() and config_path.resolve().is_relative_to(root):
            try:
                environment = yaml.safe_load(config_path.read_text()) or {}
            except yaml.YAMLError:
                environment = {}
        error = result.get("error") or report.get("error")
        success = result.get("success", report.get("success"))
        success = False if error else success if type(success) is bool else None
        episode = dict(task_suite=environment.get("task_suite", parts[0]), task=parts[-2],
                       seed=parts[-1].removeprefix("seed_"), success=success, error=error,
                       id=recording.relative_to(root).as_posix() if recording else None,
                       label=label, reason=result.get("error") or report.get("reason"), files={})
        if benchmark == "byorobotsim":
            episode.update(robot=parts[1], layout=parts[2], style=parts[3])
        for name in ("output.log", "eval_config.yaml"):
            path = job / name
            if path.is_file() and path.resolve().is_relative_to(root):
                episode["files"][name] = "/files/" + quote(path.relative_to(root).as_posix(), safe="/")
        episodes.append(episode)
    group_keys = ("task_suite", "robot") if benchmark == "byorobotsim" else ("task_suite",)
    groups = {}
    for episode in episodes:
        key = tuple(episode[field] for field in group_keys)
        groups.setdefault(key, []).append(episode)
    statistics = [dict(zip(group_keys, key), **batch_statistics(group))
                  for key, group in sorted(groups.items())]
    return dict(id=directory.name, benchmark=benchmark, episodes=episodes,
                statistics=statistics, overall=batch_statistics(episodes))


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
                if url.path in {"/api/batches", "/api/batch"}:
                    query = parse_qs(url.query)
                    benchmark = query.get("benchmark", [""])[0]
                    if benchmark not in BATCH_BENCHMARKS:
                        raise ValueError("Unknown batch benchmark")
                    batch_root = resolve(benchmark + "-batch")
                    if url.path == "/api/batches":
                        self.json([dict(id=path.name) for path in sorted(batch_root.glob("*"), reverse=True)
                                   if path.is_dir() and path.resolve().is_relative_to(batch_root)])
                    else:
                        batch_id = query.get("id", [""])[0]
                        directory = resolve(f"{benchmark}-batch/{batch_id}")
                        if not batch_id or directory.parent != batch_root or not directory.is_dir():
                            raise FileNotFoundError()
                        self.json(batch_snapshot(root, directory, benchmark))
                elif url.path == "/api/runs":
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
                elif url.path in {"/", "/libero-pro", "/byorobotsim", "/libero-pro/", "/byorobotsim/"}:
                    html = (ASSETS / "index.html").read_text()
                    html = html.replace('</head>', '<link rel="stylesheet" href="/history.css">'
                                        '<script src="/history.js" defer></script></head>')
                    html = html.replace('<body>', '<body data-history="true">')
                    self.body(html.encode(), "text/html")
                elif url.path in {"/app.js", "/style.css", "/agent.js", "/history.js", "/history.css"}:
                    assets = Path(__file__).with_name("assets") if url.path in {"/history.js", "/history.css"} else ASSETS
                    if url.path == "/agent.js":
                        assets = ROOT / "controller/viewer/assets"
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
