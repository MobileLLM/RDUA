"""Materialize portable planner geometry inside an isolated client process."""

from __future__ import annotations

import base64
from pathlib import Path
import tempfile
from typing import Any
import xml.etree.ElementTree as ET


class PlannerAssets:
    """Own temporary geometry shared by the trial client and offline controller worker."""

    def __init__(self) -> None:
        """Start without materialized geometry until a context is received."""
        self.directory: tempfile.TemporaryDirectory | None = None

    def unpack(self, context: dict[str, Any]) -> dict[str, Any]:
        """Replace declared asset names with sandbox-local files for the independent planner."""
        self.close()
        if context.get("input_type") == "rgbd":
            if "planning" in context:
                raise ValueError("RGB-D context must not contain scene planning data")
            return context
        self.directory = tempfile.TemporaryDirectory(prefix="codesign-planner-")
        planning = context["planning"]
        assets = planning.pop("asset_files")
        tree = ET.fromstring(planning["scene_xml"])
        for element in tree.iter():
            name = element.get("file")
            if name is None:
                continue
            if name not in assets or Path(name).name != name or name in {".", ".."}:
                raise ValueError("Planning model references an undeclared asset")
            path = Path(self.directory.name) / name
            path.write_bytes(base64.b64decode(assets[name], validate=True))
            element.set("file", str(path))
        planning["scene_xml"] = ET.tostring(tree, encoding="unicode")
        return context

    def close(self) -> None:
        """Release all geometry files after reset, failure, or worker exit."""
        if self.directory is not None:
            self.directory.cleanup()
            self.directory = None
