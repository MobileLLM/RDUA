"""Shared immutable numeric types used across simulator stages."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TypeAlias


Vec3: TypeAlias = tuple[float, float, float]
Quat: TypeAlias = tuple[float, float, float, float]
RGBA: TypeAlias = tuple[float, float, float, float]
Transform: TypeAlias = tuple[Vec3, Quat]


@dataclass(frozen=True)
class Aabb:
    center: Vec3
    half: Vec3
