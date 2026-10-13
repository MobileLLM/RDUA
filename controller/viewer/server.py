"""Local browser dashboard for the existing controller/model observer protocol."""

from collections import deque
from copy import deepcopy
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
import json
from pathlib import Path
from threading import RLock, Thread
from time import time
from urllib.parse import parse_qs, quote, unquote, urlsplit

from PIL import Image

from .statistics import EpisodeStatistics


class ControllerViewer:
    """Callable observer serving a standalone dashboard, with bounded history.

    HTTP runs independently of synchronous model calls. Browsers poll metadata;
    JPEGs are fetched only when their observation step changes. Bind to localhost
    by default. This is a local debugging server, not a public hosting service.
    """

    def __init__(self, *, host="127.0.0.1", port=8080, history_limit=200):
        if history_limit < 1:
            raise ValueError("history_limit must be positive")
        self._lock = RLock()
        self._closed = False
        self._version = 0
        self._sequence = 0
        self._actor_subgoal = None
        self._actor_step = 0
        self._statistics = EpisodeStatistics()
        self._state = {}
        self._models = {}
        self._host = host
        self._scene = None
        self._scene_status = None
        self._activity = "Waiting for an observation"
        self._outcome = None
        self._images = {}
        self._previews = {}
        self.history = deque(maxlen=history_limit)
        viewer = self
        assets = Path(__file__).with_name("assets")

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):
                pass

            def do_GET(self):
                path = urlsplit(self.path)
                if path.path == "/api/state":
                    with viewer._lock:
                        since = parse_qs(path.query).get("since", [None])[0]
                        if since == str(viewer._version):
                            self.send_response(204)
                            self.end_headers()
                            return
                        body = json.dumps(viewer._snapshot(), default=str).encode()
                    content_type = "application/json"
                elif path.path.startswith("/api/preview/"):
                    key = path.path.removeprefix("/api/preview/")
                    with viewer._lock:
                        body = viewer._previews.get(key)
                    if body is None:
                        self.send_error(404)
                        return
                    content_type = "image/jpeg"
                elif path.path.startswith("/api/camera/"):
                    camera = unquote(path.path.removeprefix("/api/camera/"))
                    with viewer._lock:
                        frame = viewer._images.get(camera)
                    if frame is None:
                        self.send_error(404)
                        return
                    body, content_type = frame[1], "image/jpeg"
                else:
                    files = {"/": ("index.html", "text/html"),
                             "/app.js": ("app.js", "text/javascript"),
                             "/style.css": ("style.css", "text/css")}
                    if path.path not in files:
                        self.send_error(404)
                        return
                    name, content_type = files[path.path]
                    body = (assets / name).read_bytes()
                self.send_response(200)
                self.send_header("Content-Type", content_type + ("; charset=utf-8" if content_type != "image/jpeg" else ""))
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Content-Type-Options", "nosniff")
                self.end_headers()
                try:
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):
                    pass

        self.server = ThreadingHTTPServer((host, port), Handler)
        self._thread = Thread(target=self.server.serve_forever, daemon=True)
        self._thread.start()
        self.port = self.server.server_port
        self.url = f"http://{host}:{self.port}"

    def _snapshot(self):
        return {
            "version": self._version, "state": self._state, "activity": self._activity,
            "models": self._models, "statistics": self._statistics.snapshot(),
            "scene": {**(self._scene.snapshot() if self._scene else {}),
                      **({"status": self._scene_status} if self._scene_status else {})},
            "outcome": self._outcome, "history": list(self.history),
            "history_limit": self.history.maxlen,
            "images": [{"camera_id": camera, "step": frame[0],
                        "url": f"/api/camera/{quote(camera, safe='')}?step={frame[0]}"}
                       for camera, frame in self._images.items()],
        }

    def __call__(self, update):
        with self._lock:
            if self._closed:
                return
            event = update["event"]
            self._statistics.update(update)
            if update.get("model"):
                self._models[update.get("role", "model")] = update["model"]
            state = update.get("state")
            if state is not None:
                self._state = deepcopy(state)
            scene = update.get("scene")
            if scene:
                self._update_scene(scene)
            for observation in update.get("images", ()):
                if isinstance(observation, dict):
                    continue
                old = self._images.get(observation.camera_id)
                if old is not None and old[0] == observation.step:
                    continue
                buffer = BytesIO()
                Image.fromarray(observation.pixels).convert("RGB").save(buffer, format="JPEG", quality=85)
                self._images[observation.camera_id] = (observation.step, buffer.getvalue())
            activities = {
                "planner_request": "Planner is thinking", "actor_request": "Actor is thinking",
                "plan": "Plan ready", "actor_decision": "Actor decided",
                "tool_start": "Starting tool", "tool_running": "Tool is running",
                "tool_result": "Tool finished", "completed": "Controller completed",
                "episode_end": "Episode ended", "validation_error": "Validation error",
                "model_error": "Model request failed", "runner_error": "Runner failed",
            }
            if event in activities:
                self._activity = activities[event]
            if event == "environment":
                self._outcome = deepcopy(update)
            transient = event in {"observation", "action", "transition", "tool_running"}
            transient |= event == "environment" and not any(update.get(key) for key in (
                "reason", "success", "failure", "terminated", "truncated",
            ))
            if not transient:
                entry = deepcopy({key: value for key, value in update.items()
                                  if key not in {"state", "images", "previews", "scene", "input"}})
                self._sequence += 1
                entry.update(id=self._sequence, timestamp=time(), step=self._state.get("steps", 0),
                             plan_revision=self._state.get("plan_revision", 0))
                if event == "model_request" and update.get("role") == "actor":
                    payload = update.get("payload", {})
                    if isinstance(payload, str):
                        try:
                            payload = json.loads(payload)
                        except ValueError:
                            payload = {}
                    subgoal = payload.get("subgoal", {}) if isinstance(payload, dict) else {}
                    index = self._state.get("subgoal_index", 0)
                    key = (entry["plan_revision"], index, subgoal.get("id"))
                    if key != self._actor_subgoal:
                        self._actor_subgoal = key
                        self._actor_step = 0
                    self._actor_step += 1
                    entry.update(subgoal_index=index, subgoal_step=self._actor_step)
                if state is not None:
                    entry["subgoal_index"] = state["subgoal_index"]
                    if event in {"tool_start", "tool_result", "episode_end"}:
                        entry["tool_history"] = deepcopy(state["tool_history"])
                    if event == "plan":
                        entry["subgoals"] = deepcopy(state["subgoals"])
                elif "images" in update:
                    entry["images"] = deepcopy(update["images"])
                for index, preview in enumerate(update.get("previews", ())):
                    buffer = BytesIO()
                    image = Image.fromarray(preview.pixels).convert("RGB")
                    image.thumbnail((960, 720))
                    image.save(buffer, format="JPEG", quality=90)
                    key = f"{self._sequence}/{index}"
                    self._previews[key] = buffer.getvalue()
                    entry.setdefault("previews", []).append({
                        "caption": preview.camera_id, "step": preview.step,
                        "url": f"/api/preview/{key}",
                    })
                self.history.append(entry)
                retained = {preview["url"].removeprefix("/api/preview/")
                            for item in self.history for preview in item.get("previews", ())}
                self._previews = {key: value for key, value in self._previews.items() if key in retained}
            self._version += 1

    def _ensure_scene(self):
        if self._scene is None:
            from .scene import ControllerScene
            self._scene = ControllerScene(host=self._host)
        return self._scene

    def configure_robot(self, urdf, *, world_from_base=None, joints=None):
        """Attach a local robot description; HTTP never exposes arbitrary files."""
        with self._lock:
            try:
                self._ensure_scene().configure_robot(urdf, world_from_base=world_from_base, joints=joints)
            except ImportError:
                self._scene_status = "3D requires the visualization extra: uv sync --extra visualization"
                self._version += 1
                return False
            self._scene_status = None
            self._version += 1
            return True

    def configure_obstacles(self, obstacles):
        """Attach registered collision geometry through the local Python API."""
        with self._lock:
            try:
                self._ensure_scene().configure_obstacles(obstacles)
            except ImportError:
                self._scene_status = "3D requires the visualization extra: uv sync --extra visualization"
                self._version += 1
                return False
            self._scene_status = None
            self._version += 1
            return True

    def _update_scene(self, scene):
        try:
            if self._scene is not None or "clouds" in scene:
                self._ensure_scene().update(scene, self._state.get("steps", 0))
        except ImportError:
            self._scene_status = "3D requires the visualization extra: uv sync --extra visualization"

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True
        if self._scene is not None:
            self._scene.close()
        self.server.shutdown()
        self.server.server_close()
        self._thread.join()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
