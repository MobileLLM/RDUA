"""Isolated Python worker. Its filesystem contains only runtime and input data."""

import contextlib
import io
import json
from pathlib import Path
import resource
import sys

sys.path[:0] = ["/packages", "/work"]

import numpy as np

from calculation.artifacts import ArtifactStore
from calculation.geometry import compose, inverse, rotation


class Output(io.StringIO):
    def write(self, text):
        remaining = max(0, 4000 - self.tell())
        super().write(text[:remaining])
        return len(text)


class CalculationArtifacts(ArtifactStore):
    def __init__(self, payload):
        super().__init__(payload["max_entries"])
        self._counter = payload["counter"]
        self.created = []
        for item in payload["artifacts"]:
            self._entries[item["ref"]] = (item["kind"], item["value"])

    def put(self, kind, value):
        ref = super().put(kind, value)
        self.created.append({"ref": ref, "kind": kind, "value": value})
        return ref


def main():
    resource.setrlimit(resource.RLIMIT_CPU, (5, 5))
    resource.setrlimit(resource.RLIMIT_AS, (2 * 1024**3, 2 * 1024**3))
    resource.setrlimit(resource.RLIMIT_FSIZE, (32 * 1024**2, 32 * 1024**2))
    payload = json.loads(Path("/work/request.json").read_text())
    artifacts = CalculationArtifacts(payload)
    namespace = {"np": np, "artifacts": artifacts, "rotation": rotation,
                 "compose": compose, "inverse": inverse}
    stream = Output()
    try:
        with contextlib.redirect_stdout(stream), contextlib.redirect_stderr(stream):
            exec(compile(payload["code"], "<actor-python>", "exec"), namespace)
        result = namespace.get("result")
        if len(json.dumps(result, allow_nan=False)) > 16000:
            result = {"result_ref": artifacts.put("python", result),
                      "note": "Large result stored as artifact"}
        response = {"status": "success", "output": {"result": result, "stdout": stream.getvalue()},
                    "artifacts": artifacts.created}
        # Validate before writing so unsupported values produce a recoverable error.
        encoded = json.dumps(response, allow_nan=False, default=lambda value: value.tolist())
    except Exception as exc:
        encoded = json.dumps({"status": "error", "output": {"stdout": stream.getvalue()},
                              "error": f"{type(exc).__name__}: {exc}"})
    Path("/work/response.json").write_text(encoded)


if __name__ == "__main__":
    main()
