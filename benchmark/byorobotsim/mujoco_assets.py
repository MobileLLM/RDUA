"""Prepare binary mesh assets shared by MuJoCo simulation and planning."""

from __future__ import annotations

import hashlib
import re
import struct
from typing import TYPE_CHECKING
import xml.etree.ElementTree as ET

import numpy as np

if TYPE_CHECKING:
    import mujoco


def _numbers(text: str, dtype: str) -> np.ndarray:
    """Require every whitespace-separated token without changing warning filters."""
    count = sum(1 for _ in re.finditer(r"\S+", text))
    return np.fromstring(text, sep=" ", dtype=dtype, count=count)


def externalize_meshes(tree: ET.Element) -> dict[str, bytes]:
    """Replace generated vertex/face arrays with equivalent in-memory MSH files.

    MuJoCo's numeric XML parser checks errno after allocating large vectors;
    large inline arrays can report ENOMEM even when their geometry is valid.
    Binary assets avoid that parser and keep portable planning contexts compact.
    """
    assets: dict[str, bytes] = {}
    for mesh in tree.findall("./asset/mesh"):
        if ("vertex" not in mesh.attrib or "face" not in mesh.attrib or "file" in mesh.attrib
                or set(mesh.attrib) & {"normal", "texcoord", "facenormal", "facetexcoord"}):
            continue
        vertices = _numbers(mesh.attrib["vertex"], "<f4")
        faces = _numbers(mesh.attrib["face"], "<i8")
        if (not vertices.size or vertices.size % 3 or not np.isfinite(vertices).all()
                or not faces.size or faces.size % 3 or np.any(faces < 0)
                or np.any(faces >= vertices.size // 3)):
            raise ValueError(f"Invalid inline mesh geometry: {mesh.get('name')}")
        payload = (struct.pack("<4i", vertices.size // 3, 0, 0, faces.size // 3)
                   + vertices.tobytes() + faces.astype("<i4").tobytes())
        filename = f"inline_mesh_{hashlib.sha256(payload).hexdigest()}.msh"
        assets[filename] = payload
        del mesh.attrib["vertex"]
        del mesh.attrib["face"]
        mesh.set("file", filename)
    return assets


def load_model(xml: str) -> mujoco.MjModel:
    """Compile generated MJCF through binary assets instead of large XML arrays."""
    import mujoco

    tree = ET.fromstring(xml)
    assets = externalize_meshes(tree)
    return mujoco.MjModel.from_xml_string(ET.tostring(tree, encoding="unicode"), assets=assets)
