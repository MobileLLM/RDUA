"""Host-selected candidate validation for modular and Franka hardware."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any

import yaml

from byorobotsim.sim.core.document_validation import validate_document
from byorobotsim.sim.core.base_structure import BaseStructureSpec

from ..config import ROBOT_KINDS


@dataclass(frozen=True)
class HardwarePolicy:
    """Validate one run's hardware kind and required tool without accepting agent-selected sources."""

    kind: str
    eef_tool: str

    def __post_init__(self) -> None:
        """Reject unsupported host policy selections before serving trials."""
        if self.kind not in ROBOT_KINDS:
            raise ValueError(f"Unknown robot kind: {self.kind}")

    @staticmethod
    def _document(text: Any, schema: str) -> dict[str, Any]:
        """Parse bounded YAML and validate it against the host's installed schema."""
        if not isinstance(text, str) or len(text.encode()) > 256_000:
            raise ValueError("YAML must be text smaller than 256000 bytes")
        document = yaml.safe_load(text)
        validate_document(document, schema_name=schema)
        return document

    def write_candidate(self, directory: Path, robots: Any, mount: Any) -> Any:
        """Validate every document before writing candidate YAML into a host-owned trial directory."""
        if not isinstance(robots, dict) or not 1 <= len(robots) <= 8:
            raise ValueError("Supply between one and eight robot YAML documents")
        expected = ({"robot.yaml"} if self.kind != "modular"
                    else {f"robot_{index}.yaml" for index in range(1, len(robots) + 1)})
        if set(robots) != expected:
            fixed_name = "UR5" if self.kind == "ur5" else "Franka"
            raise ValueError(f"Use robot.yaml for {fixed_name} or contiguous robot_1.yaml files for modular hardware")
        profiles = set()
        mount_frames = {"base"}

        def check_modules(modules: list[dict[str, Any]]) -> None:
            """Apply shared module resource limits before resolving physical assets."""
            if len(modules) > 256:
                raise ValueError("Use at most 256 modules")
            for module in modules:
                if module["type"] == "arm" and max(module["size_units"]) > 100:
                    raise ValueError("Arm dimensions exceed the experiment resource limit")

        for text in robots.values():
            document = self._document(text, "robot.embodiment.schema.yaml")
            if self.kind == "modular":
                if document["schema_version"] != "6.0":
                    raise ValueError("Use modular schema 6.0 with at most 256 modules")
                check_modules(document["modules"])
                for module in document["modules"]:
                    if module["type"] == "tool":
                        profiles.add(module["profile"])
            else:
                expected_source = "ur5-wsg" if self.kind == "ur5" else "franka-panda"
                if document["schema_version"] != "7.0" or document["source"] != {"embodiment": expected_source}:
                    raise ValueError(f"{self.kind} requires the installed {expected_source} embodiment with schema 7.0")
                if self.kind == "franka" and "base_structure" in document:
                    raise ValueError("deploy-franka does not allow base_structure; use deploy-adaptive-franka")
                if self.kind == "adaptive-franka" and "base_structure" in document:
                    structure = document["base_structure"]
                    check_modules(structure["modules"])
                    if structure["robot_attachment"]["robot_frame"] != "base":
                        raise ValueError("Attach the base structure to the Franka base frame")
                    support = BaseStructureSpec.from_document(structure)
                    mount_frames = {f"base_structure/{face.token()}" for face in support.mount_faces}
                tools = document.get("end_effectors", [])
                replacement = "ee_fixed_joint" if self.kind == "ur5" else "panda_hand_joint"
                if len(tools) != 1 or tools[0]["replace_joint"] != replacement:
                    raise ValueError(f"Replace only {self.kind}'s {replacement} with one required tool")
                profiles.add(tools[0]["profile"])
                pose = tools[0]["mount_pose"]
                if not math.isclose(math.hypot(*pose["quaternion_wxyz"]), 1., abs_tol=1e-6, rel_tol=0.):
                    raise ValueError("Tool mounting quaternion must have unit length")
        if profiles != {self.eef_tool}:
            raise ValueError(f"Every tool must use {self.eef_tool}")
        document = self._document(mount, "robot.mount.schema.yaml")
        instances = document["robots"]
        if len(instances) > 8:
            raise ValueError("Too many mounted robot instances for the selected hardware policy")
        stems = {Path(name).stem for name in robots}
        # A single modular file historically used the path shorthand and logical
        # key ``robot``. Keep that form valid while accepting filename-stem keys
        # for mapped hardware and for all multi-file modular submissions.
        keys = stems if self.kind == "modular" else {"robot"}
        actual_keys = {instance["robot"] for instance in instances.values()}
        if self.kind == "modular" and len(stems) == 1 and actual_keys == {"robot"}:
            hardware = directory / next(iter(robots))
        elif actual_keys != keys:
            raise ValueError("Mount hardware keys must match all submitted robots")
        else:
            hardware = {Path(name).stem: directory / name for name in robots}
        if self.kind != "modular":
            for instance in instances.values():
                bindings = instance["mounts"]
                binding = next(iter(bindings.values()))
                if (len(bindings) != 1 or binding.get("role") != "primary"
                        or binding.get("robot_frame") not in mount_frames):
                    target = "its base frame" if mount_frames == {"base"} else "an unused base_structure root face"
                    robot_name = "UR5" if self.kind == "ur5" else "Franka"
                    raise ValueError(f"Mount each {robot_name} instance once using {target} and a primary workspace mount")
        elif any("mount_yaw" in binding for instance in instances.values()
                 for binding in instance["mounts"].values()):
            raise ValueError("Modular robot mounts cannot use mount_yaw")
        for name, text in robots.items():
            (directory / name).write_text(text, encoding="utf-8")
        (directory / "mount.yaml").write_text(mount, encoding="utf-8")
        if self.kind != "modular":
            return directory / next(iter(robots))
        return hardware
