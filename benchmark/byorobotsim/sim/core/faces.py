"""Engine-neutral connection face geometry, transforms, and helpers."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Mapping, Protocol

from .spatial import (
    IDENTITY_QUAT,
    quat_from_axis_angle,
    rotate_vec,
)
from .types import Quat, Vec3


FaceNormal = str


FACE_NORMALS: Dict[FaceNormal, Vec3] = {
    "+x": (1.0, 0.0, 0.0),
    "-x": (-1.0, 0.0, 0.0),
    "+y": (0.0, 1.0, 0.0),
    "-y": (0.0, -1.0, 0.0),
    "+z": (0.0, 0.0, 1.0),
    "-z": (0.0, 0.0, -1.0),
}


@dataclass(frozen=True)
class RobotFace:
    """Reference a named face on one robot module."""

    owner_id: str
    face_id: str

    def token(self) -> str:
        """Return the canonical ``<owner_id>:<face_id>`` token."""
        return f"{self.owner_id}:{self.face_id}"


@dataclass(frozen=True)
class VoxelFace:
    """A square connection port expressed entirely in voxel units."""

    face_id: str
    owner_id: str
    local_pos: Vec3
    local_quat: Quat
    frame: str = "root"

    @property
    def ref(self) -> RobotFace:
        """Return this face's stable owner/face identifier pair."""
        return RobotFace(owner_id=self.owner_id, face_id=self.face_id)


@dataclass(frozen=True)
class SquareFace:
    """A square mount surface in module-local coordinates."""

    face_id: str
    local_pos: Vec3
    local_quat: Quat
    normal: FaceNormal
    side_length: float


def face_quat(normal: FaceNormal) -> Quat:
    """Return the quaternion that maps local +Z to a face normal."""
    if normal == "+z":
        return IDENTITY_QUAT
    if normal == "-z":
        return quat_from_axis_angle((1.0, 0.0, 0.0), math.pi)
    if normal == "+x":
        return quat_from_axis_angle((0.0, 1.0, 0.0), math.pi * 0.5)
    if normal == "-x":
        return quat_from_axis_angle((0.0, 1.0, 0.0), -math.pi * 0.5)
    if normal == "+y":
        return quat_from_axis_angle((1.0, 0.0, 0.0), -math.pi * 0.5)
    if normal == "-y":
        return quat_from_axis_angle((1.0, 0.0, 0.0), math.pi * 0.5)
    raise ValueError(f"Unknown face normal: {normal}")


def normal_vec(normal: FaceNormal) -> Vec3:
    """Return the unit vector for a named axis-aligned face normal."""
    vec = FACE_NORMALS.get(normal)
    if vec is None:
        raise ValueError(f"Unknown face normal: {normal}")
    return vec


def face_outward_normal(face: VoxelFace) -> Vec3:
    """Return the unit normal pointing out of a connection face's owner."""
    return rotate_vec(face.local_quat, (0.0, 0.0, 1.0))


def opposite_face_normal(normal: FaceNormal) -> FaceNormal:
    """Return the axis-aligned normal opposite to ``normal``."""
    table: dict[FaceNormal, FaceNormal] = {
        "+x": "-x",
        "-x": "+x",
        "+y": "-y",
        "-y": "+y",
        "+z": "-z",
        "-z": "+z",
    }
    try:
        return table[normal]
    except KeyError:
        raise ValueError(f"Unknown face normal: {normal}") from None


class FaceOwner(Protocol):
    """Provide the named mount faces used to validate a token suffix."""

    def mount_faces(self) -> Mapping[str, VoxelFace]:
        """Return this owner's supported mount faces."""


def parse_face_ref(token: str, owners: Mapping[str, FaceOwner]) -> RobotFace:
    """Resolve and validate a face token through its owning module's port table."""
    owner, sep, face = token.partition(":")
    if not sep or not owner or not face:
        raise ValueError(f"Invalid face token '{token}', expected '<owner>:<face_id>'")
    try:
        owner_faces = owners[owner].mount_faces()
    except KeyError:
        raise ValueError(f"Face token '{token}' references unknown module '{owner}'") from None
    if face not in owner_faces:
        raise ValueError(f"Face token '{token}' is not a valid port on module '{owner}'")
    return RobotFace(owner_id=owner, face_id=face)
