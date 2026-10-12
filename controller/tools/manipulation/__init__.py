"""Manipulation tools; simulator conversion does not import service dependencies."""

from importlib import import_module

_EXPORTS = {
    "ArtifactStore": "..artifacts",
    "ManipulationConfig": ".config",
    "PreparedRobot": ".preparation",
    "RobotDescription": ".preparation",
    "MujocoRobot": ".preparation",
    "describe_mujoco_robot": ".preparation",
    "mujoco_static_obstacles": ".preparation",
    "prepare_robot": ".preparation",
    "ExecutionConfig": ".setup",
    "setup_manipulation": ".setup",
    "ManipulationTools": ".registry",
    "create_manipulation_registry": ".registry",
}
__all__ = list(_EXPORTS)


def __getattr__(name):
    if name not in _EXPORTS:
        raise AttributeError(name)
    value = getattr(import_module(_EXPORTS[name], __name__), name)
    globals()[name] = value
    return value
