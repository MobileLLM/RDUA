"""Persistent evidence and offline HTTP playback without model/simulator services."""

from dataclasses import dataclass
import json
from pathlib import Path
import tempfile
import unittest
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import imageio.v2 as imageio
import numpy as np

from controller.agents.models import ImageObservation
from evaluation.logger.recording import EpisodeRecorder, write_json
from evaluation.logger.config import configuration_value, create_run_directory
from evaluation.logger.viewer import HistoryViewer


class EvaluationLoggingTests(unittest.TestCase):
    def test_videos_history_previews_and_http_seeking(self):
        with tempfile.TemporaryDirectory() as root:
            config = dict(benchmark="bench", task_suite="suite", task="task")
            directory = create_run_directory(root, config)
            self.assertNotEqual(directory, create_run_directory(root, config))
            write_json(directory / "config.json", {"environment": config})
            with EpisodeRecorder(directory, fps=10) as recorder:
                for step in range(3):
                    images = tuple(ImageObservation(camera, step, np.full((17, 21, 3), step * 90, dtype=np.uint8))
                                   for camera in ("front", "../wrist"))
                    event = dict(event="observation", state={"steps": step}, images=images)
                    recorder(event)
                    recorder(event)  # Duplicate controller notifications must not duplicate frames.
                recorder(dict(event="model_request", role="actor", instructions="Look", payload="{}",
                              input=[{"role": "user", "content": "exact request"}], previews=images))
                recorder(dict(event="model_response", role="actor", text='{"action":"finish"}',
                              response={"output": [{"type": "reasoning", "summary": []}]}))
                recorder(dict(event="environment", reason="success", success=True, steps=2))
            metadata = json.loads((directory / "recording.json").read_text())
            self.assertEqual(metadata["errors"], [])
            self.assertEqual(len(metadata["cameras"]), 2)
            for camera in metadata["cameras"]:
                self.assertEqual(camera["frames"], 3)
                reader = imageio.get_reader(directory / camera["path"])
                try:
                    self.assertEqual(reader.count_frames(), 3)
                    self.assertGreater(reader.get_data(2)[:17, :21].mean(), 170)
                finally:
                    reader.close()
            conversation = [json.loads(line) for line in (directory / "conversation.jsonl").read_text().splitlines()]
            self.assertEqual(len(conversation), 2)
            self.assertEqual(conversation[0]["input"][0]["content"], "exact request")
            self.assertIn("response", conversation[1])
            with HistoryViewer(root, port=0) as viewer:
                def fetch(path):
                    with urlopen(viewer.url + path, timeout=3) as response:
                        return response.read()
                runs = json.loads(fetch("/api/runs"))
                self.assertEqual(len(runs), 1)
                data = json.loads(fetch("/api/run?id=" + runs[0]["id"]))
                self.assertTrue(data["outcome"]["success"])
                self.assertEqual(data["statistics"]["models"]["actor"]["responses"], 1)
                self.assertTrue(fetch(data["history"][0]["previews"][0]["url"]).startswith(b"\x89PNG"))
                video_url = data["recording"]["cameras"][0]["url"]
                request = Request(viewer.url + video_url, headers={"Range": "bytes=10-29"})
                with urlopen(request, timeout=3) as response:
                    self.assertEqual(response.status, 206)
                    self.assertEqual(len(response.read()), 20)
                self.assertIn(b'data-history="true"', fetch("/"))
                for path in ("/files/../../.env", "/api/run?id=../", "/files/%2e%2e/.env"):
                    with self.assertRaises(HTTPError):
                        fetch(path)
                outside = Path(root).parent / "outside-eval-test.txt"
                outside.write_text("private")
                try:
                    (directory / "outside.txt").symlink_to(outside)
                    with self.assertRaises(HTTPError):
                        fetch("/files/" + runs[0]["id"] + "/outside.txt")
                finally:
                    outside.unlink()

    def test_mesh_snapshot_keeps_settings_without_loaded_asset_arrays(self):
        @dataclass
        class Mesh:
            source_path: Path | None
            source_unit_scale: float
            vertices: np.ndarray
            faces: np.ndarray

        mesh = Mesh(Path("robot.stl"), 0.001, np.zeros((100, 3)), np.zeros((100, 3)))
        self.assertEqual(configuration_value(mesh), {"source_path": "robot.stl", "source_unit_scale": 0.001})
        mesh.source_path = None
        self.assertEqual(len(configuration_value(mesh)["vertices"]), 100)

    def test_failed_run_still_finalizes_evidence(self):
        with tempfile.TemporaryDirectory() as root:
            with self.assertRaisesRegex(RuntimeError, "worker failed"):
                with EpisodeRecorder(root) as recorder:
                    recorder(dict(event="model_error", role="planner", error="timeout"))
                    raise RuntimeError("worker failed")
            report = json.loads((Path(root) / "report.json").read_text())
            self.assertEqual(report["reason"], "error")
            self.assertEqual(report["error"], "worker failed")
            self.assertEqual(report["statistics"]["models"]["planner"]["errors"], 1)
            recorder.close()


if __name__ == "__main__":
    unittest.main()
