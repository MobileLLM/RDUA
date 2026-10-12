"""Run short real simulation episodes in both supported layouts."""

from __future__ import annotations

import json
from pathlib import Path
import shutil
import tempfile

import imageio.v2 as imageio

from codesign.evaluation.catalog import PACKAGE, resolve_suite
from codesign.evaluation.runner import ROOT, evaluate


def main():
    """Verify real simulator success paths through the harness, without claiming task success."""
    with tempfile.TemporaryDirectory(prefix="mobilize-smoke-") as temporary:
        for mode in ("workspace-level", "task-level"):
            candidate = Path(temporary) / mode
            candidate.mkdir()
            suite = resolve_suite("roboground")
            for task in suite["tasks"]:
                directory = candidate / "tasks" / task["id"]
                directory.mkdir(parents=True)
                hardware = directory if mode == "task-level" else candidate
                for name in ("robot.yaml", "mount.yaml"):
                    shutil.copyfile(PACKAGE / "envs" / "setup" / "point_reach" / name, hardware / name)
                shutil.copyfile(ROOT / "tests" / "hold_controller.py", directory / "controller.py")
            path = evaluate("roboground", candidate, mode, seeds=[0], max_steps=2, episode_timeout_sec=60)
            report = json.loads(path.read_text())
            print(mode, json.dumps(report.get("metrics")), flush=True)
            if report["status"] != "completed":
                for task in report["tasks"]:
                    for episode in task["episodes"]:
                        print(json.dumps(episode), flush=True)
                raise RuntimeError("Simulation smoke test failed")
            assert report["metrics"]["episode_count"] == 1
            assert report["metrics"]["module_cost"] > 0
            assert report["metrics"]["effort_efficiency"] is not None
            episode = report["tasks"][0]["episodes"][0]
            episode_dir = path.parent / "point_reach" / "seed_0"
            context = json.loads((episode_dir / "context.json").read_text())
            assert episode["videos"], "Smoke workspace must expose cameras"
            assert set(episode["videos"]) == set(context["camera_ids"])
            rows = [json.loads(line) for line in (episode_dir / "trace.jsonl").read_text().splitlines()]
            for camera_id, video in episode["videos"].items():
                assert video["finalized"]
                assert video["frame_count"] == episode["steps"] + 1
                reader = imageio.get_reader(episode_dir / video["path"], format="FFMPEG")
                try:
                    assert reader.count_frames() == video["frame_count"]
                    assert reader.get_meta_data()["fps"] == 20.0
                    assert reader.get_data(0).shape[:2] == (video["encoded_height"], video["encoded_width"])
                finally:
                    reader.close()
                assert rows[-1]["observation"]["camera_rgb"][camera_id]["frame_index"] == episode["steps"]
            if mode == "workspace-level":
                controller = candidate / "tasks" / "point_reach" / "controller.py"
                controller.write_text(
                    "class Controller:\n"
                    "    def __init__(self, context):\n"
                    "        pass\n"
                    "    def control(self, obs):\n"
                    "        raise RuntimeError('intentional controller fault')\n"
                )
                failed = json.loads(evaluate("roboground", candidate, mode, seeds=[0], max_steps=1).read_text())
                assert failed["tasks"][0]["episodes"][0]["stage"] == "controller_control"
                assert failed["metrics"]["success_rate"] == 0
                assert failed["metrics"]["effort_efficiency"] is None
                fault_videos = failed["tasks"][0]["episodes"][0]["videos"]
                assert all(item["frame_count"] == 1 and item["finalized"] for item in fault_videos.values())
                assert path == candidate / "eval" / "summary.json"
                assert json.loads(path.read_text()) == failed, "A later evaluation replaces the report"
                assert not (path.parent / "inputs").exists()
                assert not (path.parent / "tasks").exists()
                mount = candidate / "mount.yaml"
                mount.write_text(mount.read_text().replace("primary_ground_mount", "nonexistent_region"))
                failed = json.loads(evaluate("roboground", candidate, mode, seeds=[0], max_steps=1).read_text())
                assert failed["tasks"][0]["episodes"][0]["stage"] == "mount_semantics"
                print("controller fault and incompatible mount classified correctly", flush=True)


if __name__ == "__main__":
    main()
