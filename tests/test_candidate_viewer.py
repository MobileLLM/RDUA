"""Read-only viewer checks, including browser video range requests."""

import json
from pathlib import Path
import tempfile
import threading
import unittest
from http.server import ThreadingHTTPServer
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from codesign.candidate_viewer.__main__ import catalog, candidate_details, make_handler


class CandidateViewerTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.folder = self.root / "suite/layout__style/0001"
        self.video = self.folder / "eval/task/seed_0/videos/front.mp4"
        self.video.parent.mkdir(parents=True)
        self.video.write_bytes(b"0123456789")
        (self.video.parent / "side.mp4").write_bytes(b"abcdefghij")
        (self.folder / "candidate.yaml").write_text("mode: task-level\n")
        (self.folder / "eval/summary.json").write_text(json.dumps({
            "status": "completed", "tasks": [{"id": "task", "episodes": [
                {"seed": 0, "success": True},
                {"seed": 1, "status": "error", "errors": [{"message": "Failed"}]},
            ]}],
        }))
        self.roots = {"First": self.root, "Second": self.root, "Missing": self.root / "missing"}
        self.server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(self.roots))
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.base = f"http://127.0.0.1:{self.server.server_port}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
        self.temp.cleanup()

    def test_multiple_roots_and_camera_discovery(self):
        listing = catalog(self.roots)
        self.assertEqual(len(listing["roots"]), 3)
        self.assertFalse(listing["roots"][2]["available"])
        self.assertEqual(listing["roots"][1]["suites"][0]["layouts"][0]["candidates"], ["0001"])
        with urlopen(self.base + "/api/candidate/1/suite/layout__style/0001") as response:
            result = json.load(response)
        seeds = result["tasks"][0]["seeds"]
        self.assertEqual([v["camera"] for v in seeds[0]["videos"]], ["front", "side"])
        self.assertTrue(seeds[0]["videos"][0]["url"].startswith("/media/1/"))
        self.assertEqual(seeds[1]["videos"], [])
        self.assertEqual(seeds[1]["episode"]["status"], "error")

    def test_video_stream_and_seek(self):
        url = self.base + "/media/0/suite/layout__style/0001/eval/task/seed_0/videos/front.mp4"
        for header, expected, content_range in [
            ("bytes=2-5", b"2345", "bytes 2-5/10"),
            ("bytes=7-", b"789", "bytes 7-9/10"),
            ("bytes=-3", b"789", "bytes 7-9/10"),
        ]:
            with urlopen(Request(url, headers={"Range": header})) as response:
                self.assertEqual(response.status, 206)
                self.assertEqual(response.headers["Content-Range"], content_range)
                self.assertEqual(response.read(), expected)
        with urlopen(url) as response:
            self.assertEqual(response.read(), b"0123456789")
            self.assertEqual(response.headers["Content-Type"], "video/mp4")
        with urlopen(Request(url, method="HEAD")) as response:
            self.assertEqual(response.headers["Content-Length"], "10")
            self.assertEqual(response.read(), b"")
        with self.assertRaises(HTTPError) as error:
            urlopen(Request(url, headers={"Range": "bytes=20-"}))
        self.assertEqual(error.exception.code, 416)

    def test_invalid_paths_and_malformed_report(self):
        for path in ["/media/0/../outside.mp4", "/api/candidate/99/suite/layout/0001"]:
            with self.assertRaises(HTTPError) as error:
                urlopen(self.base + path)
            self.assertEqual(error.exception.code, 400)
        (self.folder / "eval/summary.json").write_text("broken json")
        result = candidate_details(self.folder, "0", "suite/layout__style/0001")
        self.assertTrue(result["warnings"])
        self.assertEqual(len(result["tasks"][0]["seeds"][0]["videos"]), 2)


if __name__ == "__main__":
    unittest.main()
