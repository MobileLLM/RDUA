"""JSON stdin/stdout bridge for the backend-authoritative editor analysis."""

from __future__ import annotations

import json
import sys
import traceback
from pathlib import Path
from typing import Any, Mapping


def _failure(message: str) -> dict[str, Any]:
    """Return a safe failure response when analysis cannot be initialized."""
    return {
        "valid": False,
        "diagnostics": [{
            "severity": "error",
            "stage": "internal",
            "code": "internal_analysis_error",
            "message": message,
            "jsonPointer": "",
        }],
        "scene": None,
    }


def _analyze_request(request: Mapping[str, Any]) -> dict[str, Any]:
    """Run one request after making the repository importable to Python."""
    root = Path(request["root"]).resolve()
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    from byorobotsim.sim.editor_analysis import analyze_document

    return analyze_document(
        root,
        str(request["kind"]),
        str(request["id"]),
        request["document"],
        request.get("references", {}),
        include_collisions=bool(request.get("includeCollisions", False)),
    )


def main() -> None:
    """Read one request or serve newline-delimited requests for a persistent worker."""
    if "--serve" not in sys.argv:
        print(json.dumps(_analyze_request(json.load(sys.stdin))))
        return
    for line in sys.stdin:
        if not line.strip():
            continue
        try:
            print(json.dumps(_analyze_request(json.loads(line))), flush=True)
        except Exception:
            traceback.print_exc(file=sys.stderr)
            print(json.dumps(_failure("Authoritative analysis failed unexpectedly.")), flush=True)


if __name__ == "__main__":
    try:
        main()
    except Exception:
        traceback.print_exc(file=sys.stderr)
        print(json.dumps(_failure("Authoritative analysis failed unexpectedly.")))
