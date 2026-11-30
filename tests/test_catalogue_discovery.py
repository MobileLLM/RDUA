"""Regression checks for grouped catalogue results under the supplement's .log root."""

from __future__ import annotations

import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "benchmark"))

from tools.catalogue.__main__ import CatalogueServer
from tools.catalogue.robot_designs import design_logs, discover_designs


class CatalogueDiscoveryTests(unittest.TestCase):
    """Keep nested groups and matching sample identities independently accessible."""

    def test_nested_groups_preserve_samples_media_and_scene_selection(self) -> None:
        """Discover identical run IDs in different groups and select their own scenes."""
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            expected = []
            for group in ("modular", "experiments/batch/modular_rgbd"):
                result = root / group / "suite01-easy-1/L01S01/identical-run/result"
                result.mkdir(parents=True)
                (result / "results.log").write_text("published", encoding="utf-8")
                (result / "report.json").write_text(json.dumps({
                    "suite": "suite01-easy-1", "layout": "layout01", "style": "style01",
                    "robot_kind": "modular", "episodes": [{
                        "task": "example", "video": "demo/example.mp4",
                        "metrics": {"workspace_type": "fixture"},
                    }],
                }), encoding="utf-8")
                (result / "demo").mkdir()
                (result / "demo/example.mp4").write_bytes(b"fixture video")
                expected.append(result)
            # Trial logs must not be mistaken for published designs.
            trial = expected[0].parent / "sandbox/private/trials/001/results.log"
            trial.parent.mkdir(parents=True)
            trial.write_text("unfinished", encoding="utf-8")
            entry = {"id": "fixture", "workspace_type": "fixture", "tasks": [],
                     "default_layout": "layout01", "default_style": "style01",
                     "compatible_styles": {"layout01": ["style01"]}}
            catalogue = {"workspaces": [entry], "errors": []}
            self.assertEqual(len(design_logs(root)), 2)
            discover_designs(catalogue, root)
            self.assertEqual(catalogue["errors"], [])
            designs = entry["robot_designs"]
            self.assertEqual(len(designs), 2)
            self.assertEqual(len({design["source"] for design in designs}), 2)
            self.assertEqual(len({design["demos"][0]["url"] for design in designs}), 2)
            for design in designs:
                url = design["demos"][0]["url"]
                self.assertEqual((root / url.removeprefix("/robot-demos/")).read_bytes(), b"fixture video")
                server = CatalogueServer.__new__(CatalogueServer)
                server.get_catalogue = Mock(return_value=catalogue)
                server.builder = Mock()
                server.builder.cached.return_value = {"verified": True}
                server.submit({"workspace": "fixture", "sample": design["id"],
                               "suite": design["suite"], "kind": design["kind"],
                               "source": design["source"]})
                selected = server.builder.cached.call_args.kwargs["design"]
                self.assertEqual(selected["directory"], design["directory"])

    def test_nested_legacy_results_and_escaping_symlinks(self) -> None:
        """Keep legacy discovery while rejecting results linked outside the selected root."""
        with tempfile.TemporaryDirectory() as temporary:
            base = Path(temporary)
            root = base / "logs"
            legacy = root / "archive/suite01-easy-1/franka/L01S01/001/results.log"
            legacy.parent.mkdir(parents=True)
            legacy.write_text("workspace_type: fixture", encoding="utf-8")
            outside = base / "outside/results.log"
            outside.parent.mkdir()
            outside.write_text("outside", encoding="utf-8")
            escaped = legacy.parent.with_name("002")
            escaped.mkdir()
            (escaped / "results.log").symlink_to(outside)
            self.assertEqual(design_logs(root), [legacy])


if __name__ == "__main__":
    unittest.main()
