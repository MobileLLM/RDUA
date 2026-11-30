"""Simulation engine lookup."""

from __future__ import annotations

from .base import BaseEngine, EngineName


def get_engine(name: EngineName | str) -> BaseEngine:
    """Create an engine selected by its normalized name."""
    normalized = str(name).lower()
    if normalized == "mujoco":
        from .mujoco import MujocoEngine
        return MujocoEngine()
    if normalized == "sapien":
        from .sapien import SapienEngine
        return SapienEngine()
    raise ValueError(f"Unsupported simulation engine: {name!r}; expected 'mujoco' or 'sapien'")
