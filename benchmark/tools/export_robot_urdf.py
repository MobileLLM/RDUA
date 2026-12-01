"""Export a voxel-robot DSL document as a ROS 2-ready URDF bundle.

Example:

    uv run python tools/export_robot_urdf.py byorobotsim/envs/robot/tabletop_arm_6dof.yaml \
        --output build/tabletop_arm_6dof.urdf \
        --package-name tabletop_arm_description

The command writes the URDF to ``--output`` and its OBJ/STL assets to the
``meshes/`` directory alongside it. Install both in the ROS package named by
``--package-name`` so ``package://`` mesh references resolve through ament.
"""

from __future__ import annotations

import argparse
from html import escape
from pathlib import Path
import re
import shutil
import sys
from typing import TYPE_CHECKING


PROJECT_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MESH_DIRECTORY = "meshes"
ROS_PACKAGE_NAME = re.compile(r"^[a-z][a-z0-9_]*$")

if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

if TYPE_CHECKING:
    from byorobotsim.sim.core import CompositeRobot
    from byorobotsim.sim.engines.base import RobotDescriptionArtifact


def _parse_arguments() -> argparse.Namespace:
    """Parse command-line options for one robot-DSL export."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robot", type=Path, help="Path to a validated robot DSL YAML document.")
    parser.add_argument(
        "--output", "-o", type=Path, required=True,
        help="Destination URDF path; mesh assets are written beside this file.",
    )
    parser.add_argument(
        "--package-name", default=None,
        help="ROS 2 package that will contain the URDF and meshes (default: <robot>_description).",
    )
    parser.add_argument(
        "--relative-mesh-paths", action="store_true",
        help="Use meshes/<file> paths instead of ROS package:// URIs.",
    )
    return parser.parse_args()


def _default_package_name(robot_path: Path) -> str:
    """Build a conventional ROS description-package name from a DSL path."""
    normalized = re.sub(r"[^a-z0-9_]+", "_", robot_path.stem.lower()).strip("_")
    if not normalized or not normalized[0].isalpha():
        normalized = f"robot_{normalized}" if normalized else "robot"
    return f"{normalized}_description"


def _validate_package_name(package_name: str) -> str:
    """Return a ROS package name after enforcing the ament naming convention."""
    if not ROS_PACKAGE_NAME.fullmatch(package_name):
        raise ValueError(
            "ROS package names must begin with a lowercase letter and contain only "
            f"lowercase letters, digits, and underscores: {package_name!r}"
        )
    return package_name


def _mesh_uri(package_name: str, filename: str, *, relative: bool) -> str:
    """Return the URDF mesh reference for one exported asset."""
    relative_path = f"{DEFAULT_MESH_DIRECTORY}/{filename}"
    return relative_path if relative else f"package://{package_name}/{relative_path}"


def _write_source_meshes(
    robot: CompositeRobot,
    output_directory: Path,
    package_name: str,
    *,
    relative: bool,
) -> dict[str, str]:
    """Copy source meshes and map serializer filenames to ROS-compatible URIs."""
    replacements: dict[str, str] = {}
    mesh_directory = output_directory / DEFAULT_MESH_DIRECTORY
    for mesh in robot.meshes.values():
        if mesh.source_path is None or mesh.source_unit_scale != 1.0:
            continue
        source = mesh.source_path.resolve()
        if str(source) in replacements:
            continue
        filename = f"{mesh.name}{source.suffix.lower()}"
        destination = mesh_directory / filename
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, destination)
        replacements[str(source)] = _mesh_uri(package_name, filename, relative=relative)
    return replacements


def _write_generated_meshes(
    artifact: RobotDescriptionArtifact,
    output_directory: Path,
    package_name: str,
    *,
    relative: bool,
) -> dict[str, str]:
    """Write serializer-created mesh assets and map their URDF paths to ROS URIs."""
    replacements: dict[str, str] = {}
    for asset_path, contents in artifact.assets.items():
        asset = Path(asset_path)
        if asset.parent != Path(DEFAULT_MESH_DIRECTORY):
            raise ValueError(f"Unexpected generated mesh asset path: {asset_path!r}")
        destination = output_directory / asset
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes(contents)
        replacements[asset.as_posix()] = _mesh_uri(package_name, asset.name, relative=relative)
    return replacements


def _rewrite_mesh_paths(urdf: str, replacements: dict[str, str]) -> str:
    """Replace serializer mesh filenames without altering the generated URDF layout."""
    rewritten = urdf
    for source, uri in replacements.items():
        old = f'filename="{escape(source)}"'
        if old not in rewritten:
            raise ValueError(f"URDF does not reference expected mesh asset: {source}")
        rewritten = rewritten.replace(old, f'filename="{escape(uri)}"')
    return rewritten


def export_robot_urdf(
    robot_path: Path,
    output_path: Path,
    package_name: str,
    *,
    relative_mesh_paths: bool = False,
) -> tuple[Path, int]:
    """Resolve a DSL robot, write its URDF bundle, and return its path and mesh count."""
    from byorobotsim.sim.core import CompositeRobot, RobotSpec
    from byorobotsim.sim.engines.sapien.serializer_robot import serialize_robot

    spec = RobotSpec.from_yaml(robot_path)
    robot = CompositeRobot.from_spec(spec)
    artifact = serialize_robot(robot)
    output = output_path.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    replacements = _write_source_meshes(
        robot, output.parent, package_name, relative=relative_mesh_paths,
    )
    replacements.update(_write_generated_meshes(
        artifact, output.parent, package_name, relative=relative_mesh_paths,
    ))
    output.write_text(_rewrite_mesh_paths(artifact.xml, replacements) + "\n", encoding="utf-8")
    return output, len(replacements)


def main() -> int:
    """Run the DSL-to-URDF export command and report the generated bundle."""
    arguments = _parse_arguments()
    robot_path = arguments.robot.resolve()
    if not robot_path.is_file():
        raise FileNotFoundError(f"Robot DSL document does not exist: {robot_path}")
    package_name = _validate_package_name(arguments.package_name or _default_package_name(robot_path))
    output, mesh_count = export_robot_urdf(
        robot_path,
        arguments.output,
        package_name,
        relative_mesh_paths=arguments.relative_mesh_paths,
    )
    print(f"Exported {output}")
    print(f"Exported {mesh_count} mesh asset(s) to {output.parent / DEFAULT_MESH_DIRECTORY}")
    if arguments.relative_mesh_paths:
        print("URDF mesh paths are relative to the URDF directory.")
    else:
        print(f"URDF mesh paths use package://{package_name}/{DEFAULT_MESH_DIRECTORY}/...")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (FileNotFoundError, ValueError) as error:
        print(f"error: {error}", file=sys.stderr)
        sys.exit(2)
