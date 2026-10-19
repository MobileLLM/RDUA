"""Python calculations isolated from simulator state and host files."""

import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import numpy as np
import scipy

from .protocol import PerceptionExecution, ToolDefinition, ToolResult
from .schemas import TEXT, arguments


# These artifacts originate in camera perception or computations on those data.
# Motion-service artifacts are deliberately not passed into the calculation process.
CALCULATION_KINDS = {"points", "mask", "perception", "grasps", "python"}


def definition(tools):
    return ToolDefinition(
        "python", "Execute Python for geometric reasoning using camera-derived artifacts. "
        "Available: np, artifacts, rotation(wxyz), compose, inverse. "
        "artifacts.get(ref, kind) loads a copy (points, mask, perception, grasps, python); "
        "artifacts.put(kind, value) stores data and returns a reference. "
        "artifacts.list() lists available references. Points contain points, frame_id and "
        "world_from_object; convert to world using points @ rotation(q).T + position. "
        "artifacts.world_points(ref) returns a world-coordinate array copy. "
        "Set result to a JSON-compatible summary or constraints for grasp; use .tolist() "
        "for arrays. Standard-library, NumPy and SciPy imports are available. "
        "Variables do not persist; save large data as artifacts. Execution is isolated: "
        "no simulator, host files, network, raw obs, or motion-service artifacts. "
        "Limit: 5 CPU seconds, 10 seconds wall time. Avoid printing large arrays.",
        arguments({"code": TEXT}, ("code",)),
        lambda args, context: PerceptionExecution(lambda obs: execute(tools, args, obs)),
    )


def execute(tools, args, obs):
    """Fail closed if Linux filesystem/network/process isolation is unavailable."""
    isolation = shutil.which("bwrap")
    if not isolation:
        return ToolResult("error", error="Python requires bubblewrap isolation; unrestricted execution is disabled")
    source = Path(__file__).parent
    payload = {"code": args["code"], "counter": tools.artifacts._counter,
               "max_entries": tools.artifacts.max_entries,
               "artifacts": [{**item, "value": tools.artifacts.get(item["ref"], item["kind"])}
                             for item in tools.artifacts.list() if item["kind"] in CALCULATION_KINDS]}
    try:
        with tempfile.TemporaryDirectory(prefix="actor-calculation-") as directory:
            work = Path(directory)
            package = work / "calculation"
            package.mkdir()
            (package / "__init__.py").write_text("")
            for name in ("artifacts.py", "geometry.py", "protocol.py"):
                shutil.copyfile(source / name, package / name)
            shutil.copyfile(source / "python_worker.py", work / "worker.py")
            (work / "request.json").write_text(json.dumps(payload, allow_nan=False,
                                                        default=lambda value: value.tolist()))
            command = [isolation, "--unshare-all", "--die-with-parent", "--new-session", "--clearenv",
                       "--setenv", "OPENBLAS_NUM_THREADS", "1", "--setenv", "OMP_NUM_THREADS", "1",
                       "--ro-bind", sys.base_prefix, "/runtime", "--bind", directory, "/work",
                       "--tmpfs", "/tmp", "--dev", "/dev", "--chdir", "/work"]
            for path in ("/usr/lib", "/lib", "/lib64"):
                if Path(path).exists():
                    command.extend(["--ro-bind", path, path])
            for module in (np, scipy):
                location = Path(module.__file__).parent
                command.extend(["--ro-bind", str(location), f"/packages/{location.name}"])
                libraries = location.with_name(location.name + ".libs")
                if libraries.exists():
                    command.extend(["--ro-bind", str(libraries), f"/packages/{libraries.name}"])
            command.extend(["/runtime/bin/python3", "-I", "-S", "/work/worker.py"])
            process = subprocess.run(command, capture_output=True, text=True, timeout=10)
            response_path = work / "response.json"
            if process.returncode or response_path.is_symlink() or not response_path.is_file():
                return ToolResult("error", error=f"Isolated Python failed: {process.stderr[:1000] or process.returncode}")
            response = json.loads(response_path.read_text())
            for item in response.get("artifacts", []):
                if item["kind"] not in CALCULATION_KINDS:
                    raise ValueError("Python may only create calculation/perception artifacts")
                ref = tools.artifacts.put(item["kind"], item["value"])
                if ref != item["ref"]:
                    raise ValueError("Calculation artifact reference mismatch")
            return ToolResult(response["status"], response.get("output"), response.get("error"))
    except (OSError, ValueError, subprocess.TimeoutExpired) as exc:
        return ToolResult("error", error=f"Isolated Python failed: {exc}")
