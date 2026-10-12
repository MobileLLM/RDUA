import hashlib
import importlib.util
from pathlib import Path
import subprocess
import tempfile
import unittest


SCRIPT = Path(__file__).resolve().parents[1] / "scripts/fetch_backend_assets.py"
SPEC = importlib.util.spec_from_file_location("fetch_backend_assets", SCRIPT)
ASSETS = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(ASSETS)


class AssetChangeTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.git("init", "-q")
        self.content = b"downloaded mesh\n"
        pointer = ("version https://git-lfs.github.com/spec/v1\n"
                   f"oid sha256:{hashlib.sha256(self.content).hexdigest()}\n"
                   f"size {len(self.content)}\n")
        (self.root / "mesh.obj").write_text(pointer)
        (self.root / "config.json").write_text("{}\n")
        self.git("add", ".")
        self.git("-c", "user.name=Test", "-c", "user.email=test@example.com",
                 "commit", "-qm", "pinned assets")

    def git(self, *args):
        return subprocess.check_output(["git", "-C", str(self.root), *args])

    def test_accepts_materialized_lfs_without_attributes(self):
        (self.root / "mesh.obj").write_bytes(self.content)
        self.git("add", "mesh.obj")
        ASSETS.check_local_changes(self.root)

    def test_refuses_changed_mesh(self):
        (self.root / "mesh.obj").write_bytes(b"user mesh\n")
        with self.assertRaisesRegex(ValueError, "Local asset edits"):
            ASSETS.check_local_changes(self.root)
        self.assertEqual((self.root / "mesh.obj").read_bytes(), b"user mesh\n")

    def test_refuses_changed_configuration(self):
        (self.root / "config.json").write_text("modified\n")
        with self.assertRaisesRegex(ValueError, "Local asset edits"):
            ASSETS.check_local_changes(self.root)

    def test_refuses_removed_asset(self):
        (self.root / "mesh.obj").unlink()
        with self.assertRaisesRegex(ValueError, "Local asset removed"):
            ASSETS.check_local_changes(self.root)
