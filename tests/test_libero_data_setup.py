"""Dataset installation repairs corrupt files without accepting bad downloads."""

import hashlib
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from benchmark.setup_libero_pro_data import install_file


class DatasetSetupTests(unittest.TestCase):
    def test_verified_file_skips_network_and_corrupt_file_is_repaired(self):
        content = b"verified dataset asset"
        checksum = hashlib.sha256(content).hexdigest()
        path = "init_files/libero_goal_task/example.pruned_init"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with patch("benchmark.setup_libero_pro_data.fetch", return_value=content) as fetch:
                self.assertTrue(install_file(root, path, checksum, "sha256"))
                self.assertFalse(install_file(root, path, checksum, "sha256"))
                fetch.assert_called_once_with(path)
                (root / path).write_bytes(b"corrupt")
                self.assertTrue(install_file(root, path, checksum, "sha256"))
                self.assertEqual((root / path).read_bytes(), content)
                self.assertEqual(fetch.call_count, 2)

    def test_bad_git_blob_download_does_not_replace_existing_file(self):
        content = b"(define (problem example))"
        checksum = hashlib.sha1(f"blob {len(content)}\0".encode() + content).hexdigest()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            path = "example.bddl"
            (root / path).write_bytes(b"existing")
            with patch("benchmark.setup_libero_pro_data.fetch", return_value=b"bad download"):
                with self.assertRaisesRegex(ValueError, "Checksum mismatch"):
                    install_file(root, path, checksum, "git-sha1")
            self.assertEqual((root / path).read_bytes(), b"existing")
            self.assertFalse((root / "example.bddl.part").exists())
            with patch("benchmark.setup_libero_pro_data.fetch", return_value=content):
                self.assertTrue(install_file(root, path, checksum, "git-sha1"))
                self.assertFalse(install_file(root, path, checksum, "git-sha1"))


if __name__ == "__main__":
    unittest.main()
