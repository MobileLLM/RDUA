"""Bind persistent robot artifacts to a live manipulation service session."""

from dataclasses import asdict, dataclass, replace
from uuid import uuid4

from manipulation_tools.client import Client

from .config import ManipulationConfig
from .preparation import PreparedRobot
from .registry import create_manipulation_registry


@dataclass(frozen=True)
class ExecutionConfig:
    """Planning and execution policy, independent of cached robot geometry."""

    seed: int | None = None
    deadline_seconds: float = 120.0
    chunks: int = 16
    max_chunks: int = 32
    max_joint_angle_target_change: float = 2.0
    joint_tolerance: float = 0.01
    max_settle_steps: int = 20
    tool_position_tolerance: float | None = None
    tool_rotation_tolerance: float = 0.03


def setup_manipulation(*, prepared: PreparedRobot, server_url="http://127.0.0.1:18765",
                       scene=None, execution=None, client=None, camera_calibrations=None):
    """Register cached assets, create a fresh scene/session and return tools.

    ``scene`` is an iterable of service obstacle dictionaries, or None for no
    collision scene. Service IDs and execution settings are never cached.
    """
    execution = execution if execution is not None else ExecutionConfig()
    config = ManipulationConfig(
        **prepared.metadata, **asdict(execution), kinematics_id="pending",
        world_from_base=prepared.world_from_base, server_url=server_url,
        camera_calibrations=camera_calibrations or {},
        robot_registration=prepared.registration,
    )
    client = client or Client(server_url, read_timeout=max(125, execution.deadline_seconds + 5))
    client.ready()
    client.check_trajectory_support()
    record = client.register(**prepared.registration)
    ready = client.wait_ready(record["kinematics_id"])
    if scene is not None and ready.data.get("collision_ready") is False:
        missing = ready.data.get("collision_geometry", {}).get("missing_links", [])
        raise RuntimeError(
            "Robot preparation has incomplete collision-link coverage: "
            + ", ".join(missing)
            + ". Repair the manipulation service preparation before starting the controller."
        )
    session_id = uuid4().hex
    scene_id = None
    if scene is not None:
        record_scene = client.scene(session_id=session_id, obstacles=list(scene))
        scene_id = record_scene["scene_id"]
    config = replace(config, kinematics_id=record["kinematics_id"],
                     scene_id=scene_id, session_id=session_id)
    return create_manipulation_registry(config, client=client)
