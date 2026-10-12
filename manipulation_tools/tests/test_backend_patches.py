import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import tempfile
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/apply_backend_patches.py"
SPEC = importlib.util.spec_from_file_location("apply_backend_patches", SCRIPT)
PATCHES = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(PATCHES)


class BackendPatchTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name)
        self.project = root / "manipulation_tools"
        self.project.mkdir()
        manifest = {}
        for name, directory in (("graspgenx", "GraspGenX"), ("curobo", "curobo")):
            checkout = self.project / "ext" / directory
            checkout.mkdir(parents=True)
            self.git(checkout, "init", "-q")
            (checkout / "config").write_text("original\n")
            self.git(checkout, "add", "config")
            self.git(checkout, "-c", "user.name=Test", "-c", "user.email=test@example.com",
                     "commit", "-qm", "fixture")
            manifest[name] = {"revision": self.git(checkout, "rev-parse", "HEAD").strip()}
        self.checkout = self.project / "ext/GraspGenX"
        (self.checkout / "config").write_text("preserved edit\n")
        patch = self.git(self.checkout, "diff").encode()
        (self.checkout / "config").write_text("original\n")
        (self.project / "local.patch").write_bytes(patch)
        manifest["graspgenx"].update({
            "patch": "local.patch",
            "patch_sha256": hashlib.sha256(patch).hexdigest(),
            "files": {"config": {
                "before": hashlib.sha256(b"original\n").hexdigest(),
                "after": hashlib.sha256(b"preserved edit\n").hexdigest(),
            }},
        })
        (self.project / "backends.json").write_text(json.dumps(manifest))

    def git(self, checkout, *args):
        return subprocess.check_output(["git", "-C", str(checkout), *args], text=True)

    def test_apply_and_repeat_preserves_unrelated_edits(self):
        unrelated = self.checkout / "unrelated"
        unrelated.write_text("user work")
        self.assertIn("applied", PATCHES.apply(self.project))
        self.assertEqual((self.checkout / "config").read_text(), "preserved edit\n")
        self.assertIn("already", PATCHES.apply(self.project))
        self.assertEqual(unrelated.read_text(), "user work")

    def test_refuses_modified_target(self):
        (self.checkout / "config").write_text("other user work\n")
        with self.assertRaisesRegex(ValueError, "refusing to overwrite"):
            PATCHES.apply(self.project)
        self.assertEqual((self.checkout / "config").read_text(), "other user work\n")

    def test_refuses_wrong_revision(self):
        self.git(self.checkout, "-c", "user.name=Test", "-c", "user.email=test@example.com",
                 "commit", "--allow-empty", "-qm", "different revision")
        with self.assertRaisesRegex(ValueError, "expected"):
            PATCHES.apply(self.project)

    def test_refuses_changed_patch(self):
        (self.project / "local.patch").write_text("bad patch")
        with self.assertRaisesRegex(ValueError, "checksum"):
            PATCHES.apply(self.project)

    def test_applies_and_validates_curobo_patch(self):
        checkout = self.project / "ext/curobo"
        (checkout / "config").write_text("multidimensional launch\n")
        patch = self.git(checkout, "diff").encode()
        (checkout / "config").write_text("original\n")
        (self.project / "curobo.patch").write_bytes(patch)
        manifest_path = self.project / "backends.json"
        manifest = json.loads(manifest_path.read_text())
        manifest["curobo"].update({
            "patch": "curobo.patch",
            "patch_sha256": hashlib.sha256(patch).hexdigest(),
            "files": {"config": {
                "before": hashlib.sha256(b"original\n").hexdigest(),
                "after": hashlib.sha256(b"multidimensional launch\n").hexdigest(),
            }},
        })
        manifest_path.write_text(json.dumps(manifest))
        self.assertIn("curobo local changes applied", PATCHES.apply(self.project))
        self.assertEqual((checkout / "config").read_text(), "multidimensional launch\n")
        self.assertIn("curobo patch already applied", PATCHES.apply(self.project))
        (checkout / "config").write_text("user changes\n")
        with self.assertRaisesRegex(ValueError, "curobo.*refusing to overwrite"):
            PATCHES.apply(self.project)


if __name__ == "__main__":
    unittest.main()
