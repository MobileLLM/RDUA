"""Run with: uv run python -m codesign.candidate_viewer."""

import argparse
import json
import mimetypes
import re
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import quote, unquote, urlsplit


# Add more named candidate folders here. Relative paths start at the repository.
REPOSITORY = Path(__file__).resolve().parents[2]
CANDIDATE_ROOTS = {
    "Baseline": REPOSITORY / "codesign" / "baseline" / "candidates",
}
STATIC = Path(__file__).with_name("static")


def read_json(path):
    try:
        return json.loads(path.read_text(encoding="utf-8")), None
    except FileNotFoundError:
        return {}, None
    except (OSError, ValueError) as error:
        return {}, f"Could not read {path.name}: {error}"


def catalog(roots):
    entries = []
    for root_id, (name, root) in enumerate(roots.items()):
        suites = []
        if root.is_dir():
            for suite in sorted(root.iterdir()):
                if not suite.is_dir() or suite.name.startswith("."):
                    continue
                layouts = []
                for layout in sorted(suite.iterdir()):
                    if not layout.is_dir() or layout.name.startswith("."):
                        continue
                    candidates = [
                        item.name for item in sorted(layout.iterdir())
                        if item.is_dir() and not item.name.startswith(".")
                        and ((item / "candidate.yaml").is_file() or (item / "eval").is_dir())
                    ]
                    if candidates:
                        layouts.append({"id": layout.name, "candidates": candidates})
                if layouts:
                    suites.append({"id": suite.name, "layouts": layouts})
        entries.append({"id": str(root_id), "name": name, "suites": suites,
                        "available": root.is_dir()})
    return {"roots": entries}


def candidate_details(folder, root_id, relative):
    summary, error = read_json(folder / "eval" / "summary.json")
    if not isinstance(summary, dict):
        summary, error = {}, "Evaluation summary must be a JSON object."
    warnings = [error] if error else []
    tasks = {}
    for task in summary.get("tasks", []):
        if isinstance(task, dict) and isinstance(task.get("id"), str):
            tasks[task["id"]] = {"id": task["id"], "summary": task, "seeds": []}
    for parent in (folder / "tasks", folder / "eval"):
        if parent.is_dir():
            for task_dir in sorted(parent.iterdir()):
                if task_dir.is_dir() and not task_dir.name.startswith("."):
                    tasks.setdefault(task_dir.name, {"id": task_dir.name, "summary": {}, "seeds": []})
    for task in tasks.values():
        task_dir = folder / "eval" / task["id"]
        report, error = read_json(task_dir / "summary.json")
        if error:
            warnings.append(f"{task['id']}: {error}")
        if isinstance(report, dict) and report:
            task["summary"] = report
        episodes = {
            f"seed_{episode['seed']}": episode
            for episode in task["summary"].get("episodes", [])
            if isinstance(episode, dict) and "seed" in episode
        }
        seed_names = set(episodes)
        if task_dir.is_dir():
            seed_names.update(p.name for p in task_dir.glob("seed_*") if p.is_dir())
        for seed_name in sorted(seed_names, key=lambda name: (len(name), name)):
            seed_dir = task_dir / seed_name
            episode, error = read_json(seed_dir / "episode.json")
            if error:
                warnings.append(f"{task['id']}/{seed_name}: {error}")
            videos = []
            for video in sorted((seed_dir / "videos").glob("*.mp4")):
                video_relative = video.relative_to(folder).as_posix()
                videos.append({"camera": video.stem,
                               "url": f"/media/{root_id}/{quote(relative + '/' + video_relative, safe='/')}"})
            task["seeds"].append({"id": seed_name, "episode": episode or episodes.get(seed_name, {}),
                                  "videos": videos})
    feedback = folder / "eval" / "feedback.md"
    design = folder / "design.md"
    return {"summary": summary, "tasks": list(tasks.values()), "warnings": warnings,
            "design": design.read_text(encoding="utf-8") if design.is_file() else "",
            "feedback": feedback.read_text(encoding="utf-8") if feedback.is_file() else ""}


def inside(root, relative):
    path = (root / relative).resolve()
    if not path.is_relative_to(root.resolve()):
        raise ValueError("Path outside candidate folder")
    return path


def make_handler(roots):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            self.route(False)

        def do_HEAD(self):
            self.route(True)

        def route(self, head):
            path = unquote(urlsplit(self.path).path)
            try:
                if path == "/api/catalog":
                    self.send_json(catalog(roots), head)
                    return
                if path.startswith(("/api/candidate/", "/media/")):
                    prefix = "/api/candidate/" if path.startswith("/api/") else "/media/"
                    root_id, relative = path[len(prefix):].split("/", 1)
                    if not root_id.isdecimal() or int(root_id) >= len(roots):
                        raise ValueError("Unknown candidate folder")
                    root = list(roots.values())[int(root_id)]
                    target = inside(root, relative)
                    if prefix == "/api/candidate/":
                        if len(Path(relative).parts) != 3 or not target.is_dir():
                            self.send_error(404, "Candidate not found")
                            return
                        self.send_json(candidate_details(target, root_id, relative), head)
                    elif target.suffix.lower() == ".mp4":
                        self.send_file(target, head)
                    else:
                        self.send_error(404)
                    return
                assets = {"/": "index.html", "/app.js": "app.js", "/style.css": "style.css"}
                if path in assets:
                    self.send_file(STATIC / assets[path], head)
                else:
                    self.send_error(404)
            except (ValueError, IndexError):
                self.send_error(400, "Invalid candidate path")
            except OSError:
                self.send_error(404, "Artifact not available")

        def send_json(self, value, head):
            body = json.dumps(value).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            if not head:
                self.wfile.write(body)

        def send_file(self, path, head):
            # Stream videos and honor byte ranges so browser seeking works.
            with path.open("rb") as stream:
                size = path.stat().st_size
                start, end = 0, size - 1
                range_header = self.headers.get("Range")
                if range_header:
                    match = re.fullmatch(r"bytes=(\d*)-(\d*)", range_header)
                    if not match or not any(match.groups()):
                        self.bad_range(size)
                        return
                    first, last = match.groups()
                    if first:
                        start = int(first)
                        end = min(int(last), end) if last else end
                    else:
                        start = max(0, size - int(last))
                    if start > end or start >= size:
                        self.bad_range(size)
                        return
                self.send_response(206 if range_header else 200)
                self.send_header("Content-Type", mimetypes.guess_type(path)[0] or "application/octet-stream")
                self.send_header("Accept-Ranges", "bytes")
                self.send_header("Content-Length", str(max(0, end - start + 1)))
                self.send_header("Cache-Control", "no-cache")
                if range_header:
                    self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
                self.end_headers()
                if not head:
                    stream.seek(start)
                    remaining = end - start + 1
                    try:
                        while remaining > 0:
                            chunk = stream.read(min(1024 * 1024, remaining))
                            if not chunk:
                                break
                            self.wfile.write(chunk)
                            remaining -= len(chunk)
                    except (BrokenPipeError, ConnectionResetError):
                        pass

        def bad_range(self, size):
            self.send_response(416)
            self.send_header("Content-Range", f"bytes */{size}")
            self.send_header("Content-Length", "0")
            self.end_headers()

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", default=8000, type=int)
    args = parser.parse_args()
    roots = {name: Path(path).resolve() for name, path in CANDIDATE_ROOTS.items()}
    server = ThreadingHTTPServer((args.host, args.port), make_handler(roots))
    print(f"Candidate viewer: http://{args.host}:{server.server_port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
