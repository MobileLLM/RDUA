"""Exercise the browser transport with real controller events, without a simulator."""

import json
import unittest
from concurrent.futures import ThreadPoolExecutor
from io import BytesIO
from urllib.error import HTTPError
from urllib.request import urlopen

import numpy as np
from PIL import Image

from controller.agents.models import ImageObservation
from controller.viewer.server import ControllerViewer
from tests.support.agents import (
    FakeActor,
    FakePlanner,
    finish,
    make_controller,
    observation,
    plan,
)


class WebViewerTests(unittest.TestCase):
    def fetch(self, viewer, path="/api/state"):
        with urlopen(viewer.url + path, timeout=3) as response:
            return response.status, response.read()

    def snapshot(self, viewer):
        return json.loads(self.fetch(viewer)[1])

    def test_serves_assets_and_final_frame_without_viser(self):
        with ControllerViewer(port=0) as viewer:
            for path in ("/", "/app.js", "/style.css"):
                self.assertEqual(self.fetch(viewer, path)[0], 200)
            controller = make_controller(observer=viewer)
            controller.control(observation())
            controller.on_step(observation(42))
            controller.on_episode_end("time_limit", observation(42))
            snapshot = self.snapshot(viewer)
            self.assertEqual(snapshot["state"]["status"], "budget_exhausted")
            self.assertEqual(
                snapshot["state"]["tool_history"][-1]["status"], "interrupted"
            )
            self.assertEqual(snapshot["images"][0]["step"], 1)
            status, jpeg = self.fetch(viewer, snapshot["images"][0]["url"])
            self.assertEqual(status, 200)
            self.assertEqual(Image.open(BytesIO(jpeg)).getpixel((0, 0)), (42, 42, 42))
            self.assertEqual(
                self.fetch(viewer, f"/api/state?since={snapshot['version']}")[0], 204
            )
            for path in ("/api/camera/missing", "/../vlm.py"):
                with self.assertRaises(HTTPError) as error:
                    self.fetch(viewer, path)
                self.assertEqual(error.exception.code, 404)
        viewer.close()
        viewer({"event": "ignored"})
        self.assertFalse(viewer._thread.is_alive())

    def test_statistics_survive_timeline_eviction(self):
        with ControllerViewer(port=0, history_limit=1) as viewer:
            viewer({"event": "model_request", "role": "actor"})
            viewer(
                {
                    "event": "model_response",
                    "role": "actor",
                    "duration_seconds": 2,
                    "usage": {"input_tokens": 12, "output_tokens": 3},
                }
            )
            viewer(
                {
                    "event": "environment",
                    "reason": "step_limit",
                    "timing": {"simulated_seconds": 1},
                }
            )
            snapshot = self.snapshot(viewer)
            self.assertEqual(len(snapshot["history"]), 1)
            self.assertEqual(snapshot["statistics"]["models"]["actor"]["requests"], 1)
            self.assertEqual(
                snapshot["statistics"]["models"]["actor"]["input_tokens"], 12
            )
            self.assertEqual(snapshot["statistics"]["timing"]["simulated_seconds"], 1)

    def test_model_metadata_bounded_history_and_late_join(self):
        with ControllerViewer(port=0, history_limit=3) as viewer:
            controller = make_controller(observer=viewer)
            controller.control(observation())
            event = {
                "event": "model_request",
                "role": "actor",
                "request_id": 2,
                "instructions": "Look carefully",
                "payload": {"goal": "move"},
                "images": [{"camera_id": "front", "step": 0, "group": "current"}],
            }
            viewer(event)
            event["payload"]["goal"] = "changed"
            viewer(
                {
                    "event": "model_response",
                    "role": "actor",
                    "text": "<script>bad()</script>",
                }
            )
            viewer(
                {"event": "model_error", "role": "actor", "error": "network failure"}
            )
            with ThreadPoolExecutor(max_workers=2) as pool:
                snapshots = list(pool.map(lambda _: self.snapshot(viewer), range(2)))
            self.assertEqual(snapshots[0], snapshots[1])
            history = snapshots[0]["history"]
            self.assertEqual(len(history), 3)
            self.assertEqual(history[0]["payload"]["goal"], "move")
            self.assertEqual(history[0]["images"][0]["group"], "current")
            self.assertEqual(history[1]["text"], "<script>bad()</script>")
            self.assertEqual(len(snapshots[0]["images"]), 1)
            self.assertEqual(len({item["id"] for item in history}), 3)

    def test_replan_completion_and_environment_outcome(self):
        with ControllerViewer(port=0) as viewer:
            controller = make_controller(
                observer=viewer,
                actor=FakeActor(
                    {"action": "replan", "reason": "Blocked"},
                    finish(),
                ),
            )
            controller.planner = FakePlanner(plan("old"), plan("new"))
            controller.control(observation())
            viewer(
                {"event": "environment", "success": False, "reason": "controller_done"}
            )
            snapshot = self.snapshot(viewer)
            self.assertEqual(snapshot["state"]["plan_revision"], 2)
            self.assertEqual(snapshot["state"]["subgoals"][0]["id"], "new")
            self.assertEqual(snapshot["state"]["subgoal_index"], 1)
            self.assertEqual(snapshot["state"]["status"], "completed")
            self.assertFalse(snapshot["outcome"]["success"])
            self.assertEqual(
                len(
                    [entry for entry in snapshot["history"] if entry["event"] == "plan"]
                ),
                2,
            )

    def test_model_previews_keep_initial_and_current_images_and_persist_model_stat(
        self,
    ):
        with ControllerViewer(port=0, history_limit=1) as viewer:
            viewer(
                {
                    "event": "model_request",
                    "model": "vision-model",
                    "role": "actor",
                    "previews": (
                        ImageObservation(
                            "subgoal_start/front",
                            0,
                            np.full((8, 8, 3), 20, dtype=np.uint8),
                        ),
                        ImageObservation(
                            "current/front", 4, np.full((8, 8, 3), 90, dtype=np.uint8)
                        ),
                    ),
                }
            )
            snapshot = self.snapshot(viewer)
            for preview, value in zip(
                snapshot["history"][0]["previews"], (20, 90), strict=True
            ):
                with Image.open(
                    BytesIO(self.fetch(viewer, preview["url"])[1])
                ) as image:
                    self.assertEqual(image.getpixel((0, 0)), (value, value, value))
            viewer({"event": "model_response", "text": "Done"})
            self.assertEqual(self.snapshot(viewer)["models"], {"actor": "vision-model"})
            self.assertEqual(viewer._previews, {})

    def test_history_limit_validation(self):
        with self.assertRaises(ValueError):
            ControllerViewer(port=0, history_limit=0)

    def test_actor_request_steps_reset_and_survive_history_eviction(self):
        with ControllerViewer(port=0, history_limit=1) as viewer:
            state = {"steps": 20, "plan_revision": 1, "subgoal_index": 0}
            request = {
                "event": "model_request",
                "role": "actor",
                "payload": json.dumps({"subgoal": {"id": "pick"}}),
            }
            viewer({"event": "observation", "state": state})
            for step in (1, 2, 3):
                viewer(request)
                entry = self.snapshot(viewer)["history"][0]
                self.assertEqual(entry["subgoal_step"], step)
                self.assertEqual(entry["subgoal_index"], 0)
            viewer({"event": "observation", "state": {**state, "subgoal_index": 1}})
            viewer({**request, "payload": {"subgoal": {"id": "place"}}})
            entry = self.snapshot(viewer)["history"][0]
            self.assertEqual((entry["subgoal_index"], entry["subgoal_step"]), (1, 1))
            viewer({"event": "observation", "state": {**state, "plan_revision": 2}})
            viewer(request)
            self.assertEqual(self.snapshot(viewer)["history"][0]["subgoal_step"], 1)

    def test_previews_are_immutable_history_images_and_evicted_with_their_event(self):
        with ControllerViewer(port=0, history_limit=2) as viewer:
            pixels = np.full((20, 30, 3), 80, dtype=np.uint8)
            viewer(
                {
                    "event": "tool_result",
                    "previews": (
                        ImageObservation("Call 1 / SAM3 / red cube", 0, pixels),
                    ),
                }
            )
            pixels[:] = 0
            snapshot = self.snapshot(viewer)
            preview = snapshot["history"][0]["previews"][0]
            self.assertEqual(snapshot["images"], [])
            self.assertNotIn("pixels", json.dumps(snapshot))
            with Image.open(BytesIO(self.fetch(viewer, preview["url"])[1])) as image:
                self.assertEqual(image.getpixel((0, 0)), (80, 80, 80))
            # Normal simulator steps must not displace the agent/tool timeline.
            for step in range(20):
                viewer({"event": "environment", "steps": step, "success": False})
            self.assertEqual(len(self.snapshot(viewer)["history"]), 1)
            viewer({"event": "model_response", "text": "first"})
            self.assertEqual(self.fetch(viewer, preview["url"])[0], 200)
            viewer({"event": "model_response", "text": "second"})
            with self.assertRaises(HTTPError) as error:
                self.fetch(viewer, preview["url"])
            self.assertEqual(error.exception.code, 404)
            self.assertEqual(viewer._previews, {})


if __name__ == "__main__":
    unittest.main()
