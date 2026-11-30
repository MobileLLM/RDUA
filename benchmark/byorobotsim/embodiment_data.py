"""Locate local embodiment assets and load gripper definitions."""

from __future__ import annotations

import os
from pathlib import Path
import sys
from xml.etree import ElementTree


ENVIRONMENT_VARIABLE = "BYOROBOTSIM_EMBODIMENTS_DIR"
PACKAGE_ROOT = Path(__file__).resolve().parent / "embodiments"
SUPPORTED_GRIPPER_PROFILES = (
    "gloria_m", "piper_hand", "robotiq_2f_140", "robotiq_2f_85", "robotiq_3f", "robotiq_hande",
)


def user_embodiment_root() -> Path:
    """Return the legacy user-data directory for existing asset installations."""
    if sys.platform == "win32":
        data_home = Path(os.environ.get("LOCALAPPDATA") or Path.home() / "AppData" / "Local")
    elif sys.platform == "darwin":
        data_home = Path.home() / "Library" / "Application Support"
    else:
        data_home = Path(os.environ.get("XDG_DATA_HOME") or Path.home() / ".local" / "share")
    return data_home / "byorobotsim" / "embodiments" / "master"


def embodiment_root() -> Path:
    """Choose an explicit directory, the local asset bundle, or the legacy directory."""
    override = os.environ.get(ENVIRONMENT_VARIABLE)
    if override:
        return Path(override).expanduser().resolve()
    if (PACKAGE_ROOT / "arms" / "armbot" / "manifest.json").is_file():
        return PACKAGE_ROOT
    return user_embodiment_root()


def list_available_gripper_profiles() -> tuple[str, ...]:
    """List supported gripper profiles whose assets are installed."""
    root = embodiment_root() / "grippers"
    return tuple(
        profile_id for profile_id in SUPPORTED_GRIPPER_PROFILES
        if (
            (root / profile_id / "manifest.json").is_file()
            or ((root / profile_id / "config.json").is_file() and (root / profile_id / "gripper.urdf").is_file())
        )
    )


def load_gripper_urdf(profile_id: str) -> ElementTree.Element:
    """Read a gripper URDF and correct known dataset visual export defaults."""
    root = ElementTree.parse(embodiment_root() / "grippers" / profile_id / "gripper.urdf").getroot()
    if profile_id == "piper_hand":
        # The standalone STL export has no texture maps and assigns the same
        # pale CAD color to every link. Match the full Piper URDF's materials,
        # while retaining any explicitly customized visual colors.
        exported_color = (0.792156862745098, 0.819607843137255, 0.933333333333333, 1.0)
        for link_name, rgba in (
            ("gripper_base", "0.1 0.1 0.1 1"),
            ("link7", "0.2 0.2 0.2 1"),
            ("link8", "0.2 0.2 0.2 1"),
        ):
            for color in root.findall(f"link[@name='{link_name}']/visual/material/color"):
                values = tuple(float(value) for value in color.get("rgba", "").split())
                if len(values) == 4 and all(abs(a - b) < 1e-6 for a, b in zip(values, exported_color)):
                    color.set("rgba", rgba)
    return root
