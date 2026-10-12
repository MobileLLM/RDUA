import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from manipulation_tools.server.config import load_paths
from manipulation_tools.server.setup import inspect_paths


class SetupTests(unittest.TestCase):
    def test_default_gloria_source_is_self_contained_and_matches_provenance(self):
        project = Path(__file__).resolve().parents[1]
        source = load_paths(project / "configs/local.yaml").gloria_source
        self.assertEqual(source, project / "assets/grippers/gloria_m")
        manifest = json.loads((source / "manifest.json").read_text())
        for link in manifest["links"].values():
            for item in (link, *link.get("visual_meshes", [])):
                if "mesh" in item:
                    mesh = (source / item["mesh"]).resolve()
                    self.assertTrue(mesh.is_relative_to(source))
                    self.assertTrue(mesh.is_file())
        provenance = json.loads((source / "provenance.json").read_text())
        for name, record in provenance["files"].items():
            self.assertEqual(
                hashlib.sha256((source / name).read_bytes()).hexdigest(),
                record["sha256"],
                name,
            )

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.config = self.root / "local.yaml"
        self.config.write_text(
            "paths:\n"
            "    data_dir: data\n"
            "    curobo: ext/curobo\n"
            "    graspgenx: ext/GraspGenX\n"
            "    gloria_source: gloria\n",
            encoding="utf-8",
        )

    def test_paths_are_independent_of_working_directory(self):
        previous = Path.cwd()
        try:
            os.chdir(self.root.parent)
            paths = load_paths(self.config)
        finally:
            os.chdir(previous)
        self.assertEqual(paths.data_dir, self.root / "data")
        self.assertEqual(paths.curobo, self.root / "ext/curobo")

    def test_initialization_is_repeatable_and_never_claims_backend_readiness(self):
        paths = load_paths(self.config)
        report = inspect_paths(paths)
        self.assertFalse(paths.data_dir.exists())
        self.assertFalse(report["prerequisites_present"])
        for backend in (paths.curobo, paths.graspgenx):
            backend.mkdir(parents=True)
            (backend / "pyproject.toml").touch()
        (paths.gloria_source / "urdf").mkdir(parents=True)
        (paths.gloria_source / "meshes").mkdir()
        (paths.gloria_source / "manifest.json").touch()
        (paths.gloria_source / "urdf/Gloria_M.urdf").touch()
        report = inspect_paths(paths, initialize=True)
        marker = paths.data_dir / "robots/existing.json"
        marker.write_text("preserve me")
        self.assertEqual(report, inspect_paths(paths, initialize=True))
        self.assertEqual(marker.read_text(), "preserve me")
        self.assertTrue(report["prerequisites_present"])
        self.assertEqual(report["backend_readiness"], "not_implemented")

    def test_invalid_config_is_rejected(self):
        for value in ("null", "[]", "paths: {}", "paths: wrong", "paths: {}\nextra: 1"):
            with self.subTest(value=value):
                self.config.write_text(value)
                with self.assertRaises(ValueError):
                    load_paths(self.config)

    def test_cli_missing_prerequisites_and_bad_yaml(self):
        command = [sys.executable, "-m", "manipulation_tools.server.setup",
                   "--config", str(self.config)]
        result = subprocess.run(command, capture_output=True, text=True)
        self.assertEqual(result.returncode, 1, result.stderr)
        self.assertIn('"backend_readiness": "not_implemented"', result.stdout)
        self.config.write_text("paths: [")
        result = subprocess.run(command, capture_output=True, text=True)
        self.assertEqual(result.returncode, 2)
        self.assertNotIn("Traceback", result.stderr)

    def test_client_import_has_no_third_party_dependencies(self):
        source = Path(__file__).resolve().parents[1] / "src"
        code = (
            "import sys; "
            f"sys.path.insert(0, {str(source)!r}); "
            "import manipulation_tools.client; "
            "assert not any(m in sys.modules for m in "
            "('torch', 'curobo', 'graspgenx', 'yaml'))"
        )
        result = subprocess.run([sys.executable, "-S", "-c", code], capture_output=True)
        self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
