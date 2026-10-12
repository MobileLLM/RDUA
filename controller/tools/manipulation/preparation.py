"""Content-addressed robot exports, independent of service and episode state."""

from dataclasses import asdict, dataclass
import fcntl
import hashlib
import json
from pathlib import Path
import shutil
import tempfile
import warnings
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import trimesh

from ..geometry import pose as validate_pose


GLORIA_REGISTRATION = (Path(__file__).resolve().parents[3] /
                       "manipulation_tools/data/grippers/generated/gloria_m/registration.json")
EXPORT_VERSION = 2


def pose(position, rotation):
    x, y, z, w = Rotation.from_matrix(rotation).as_quat()
    return {"position": np.asarray(position).tolist(),
            "quaternion_wxyz": [float(w), float(x), float(y), float(z)]}


def origin(element, transform):
    p, q = transform
    w, x, y, z = q
    # Gimbal lock still produces an equivalent, valid URDF rotation.
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", message="Gimbal lock detected", category=UserWarning)
        rpy = Rotation.from_quat([x, y, z, w]).as_euler('xyz')
    ET.SubElement(element, 'origin', xyz=' '.join(map(str, p)), rpy=' '.join(map(str, rpy)))


def export_robot(robot, directory):
    root = ET.Element('robot', name=robot.name)
    (directory/'meshes').mkdir(parents=True, exist_ok=True)
    collision_meshes = {item.mesh for link in robot.links for item in link.collisions
                        if item.shape == 'mesh'}
    for name, mesh in robot.meshes.items():
        geometry = trimesh.Trimesh(vertices=mesh.vertices, faces=mesh.faces, process=False)
        geometry.export(
            directory/'meshes'/f'{name}.obj', include_normals=True)
        if name in collision_meshes:
            # MuJoCo collides meshes as convex hulls. Raw CAD surfaces can be
            # open or inconsistently wound: voxel sphere fitting then mistakes
            # exterior space for solid material and creates phantom collisions.
            geometry.convex_hull.export(directory/'meshes'/f'{name}.collision.obj')
    for link in robot.links:
        node = ET.SubElement(root, 'link', name=link.id)
        for tag, geometries in [('visual', link.visuals), ('collision', link.collisions)]:
            for item in geometries:
                element = ET.SubElement(node, tag, name=item.id)
                origin(element, item.transform)
                geometry = ET.SubElement(element, 'geometry')
                if item.shape == 'mesh':
                    suffix = '.collision.obj' if tag == 'collision' else '.obj'
                    ET.SubElement(geometry, 'mesh', filename=f'meshes/{item.mesh}{suffix}')
                elif item.shape == 'box':
                    ET.SubElement(geometry, 'box', size=' '.join(str(2*v) for v in item.size))
                elif item.shape == 'sphere':
                    ET.SubElement(geometry, 'sphere', radius=str(item.size[0]))
                elif item.shape == 'cylinder':
                    ET.SubElement(geometry, 'cylinder', radius=str(item.size[0]), length=str(2*item.size[1]))
                else:
                    raise ValueError(f'unsupported robot geometry: {item.shape}')
                if tag == 'visual':
                    material = ET.SubElement(element, 'material', name=f'{item.id}_material')
                    ET.SubElement(material, 'color', rgba=' '.join(map(str, item.rgba)))
    for joint in robot.joints:
        node = ET.SubElement(root, 'joint', name=joint.id, type=joint.type)
        ET.SubElement(node, 'parent', link=joint.parent_link)
        ET.SubElement(node, 'child', link=joint.child_link)
        origin(node, joint.origin)
        if joint.type != 'fixed':
            ET.SubElement(node, 'axis', xyz=' '.join(map(str, joint.axis)))
            lo, hi = joint.control.position_limits
            ET.SubElement(node, 'limit', lower=str(lo), upper=str(hi), effort=str(joint.control.max_effort), velocity='4')
    ET.indent(root, space='    ')
    ET.ElementTree(root).write(directory/'robot.urdf', encoding='unicode')


@dataclass(frozen=True)
class PreparedRobot:
    """Persistent robot artifacts plus a separately cached world placement."""

    directory: Path
    placement_directory: Path

    @property
    def registration(self):
        spec = json.loads((self.directory / "registration.json").read_text())
        return spec | {"asset_root": str(self.directory)}

    @property
    def metadata(self):
        return json.loads((self.directory / "manipulation-metadata.json").read_text())

    @property
    def world_from_base(self):
        return json.loads((self.placement_directory / "placement.json").read_text())


def _encode(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(f"Unsupported robot metadata: {type(value)}")


def _json(value):
    return json.dumps(value, default=_encode, sort_keys=True, allow_nan=False, indent=4) + "\n"


def _file_hash(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def _valid(directory, required):
    try:
        manifest = json.loads((directory / "manifest.json").read_text())
        files = manifest["files"]
        return (manifest["version"] == EXPORT_VERSION and required <= files.keys() and all(
            (directory / name).resolve().is_relative_to(directory.resolve())
            and _file_hash(directory / name) == expected for name, expected in files.items()))
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return False


def _publish(root, key, build, required):
    root.mkdir(parents=True, exist_ok=True)
    destination = root / key
    with (root / ".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if not _valid(destination, required):
            with tempfile.TemporaryDirectory(dir=root, prefix=".prepare-") as temporary:
                staging = Path(temporary)
                build(staging)
                files = {str(path.relative_to(staging)): _file_hash(path)
                         for path in sorted(staging.rglob("*")) if path.is_file()}
                (staging / "manifest.json").write_text(_json({"version": EXPORT_VERSION, "files": files}))
                if destination.exists():
                    shutil.rmtree(destination)
                staging.rename(destination)
    return destination


def prepare_robot(*, robot, mount, cache_dir="./cache", workspace=None,
                  initial_joints=None, active_joints=None, joint_map=None,
                  gripper_registration=None):
    """Resolve a single Gloria robot and cache its URDF, meshes and metadata.

    ``robot`` accepts a CompositeRobot, RobotSpec, or modular robot YAML path.
    ``mount`` accepts a resolved world pose, RobotMount(s), or mount YAML path.
    Workspace-relative mounts require ``workspace``. Resolved robots may supply
    authored ``initial_joints``; live observations must not be used as defaults.
    """
    from byorobotsim.sim.core import CompositeRobot, RobotSpec

    authored = {}
    if isinstance(robot, (str, Path)):
        robot = RobotSpec.from_yaml(robot)
    if isinstance(robot, RobotSpec):
        authored.update(robot.initial_pose_rad)
        robot = CompositeRobot.from_spec(robot)
    if not isinstance(robot, CompositeRobot):
        raise TypeError("robot must be a CompositeRobot, RobotSpec, or modular robot YAML path")
    if len(robot.gripper_controls) != 1:
        raise ValueError("Automatic preparation requires one Gloria gripper")
    gripper, control = next(iter(robot.gripper_controls.items()))
    module = robot.voxel.modules.get(gripper) if robot.voxel is not None else None
    if getattr(module, "profile", None) != "gloria_m":
        raise ValueError("Automatic preparation currently supports gloria_m")
    positions = dict(robot.joint_pose_zero().positions_rad)
    positions.update(control.open_targets)
    positions.update(authored)
    if isinstance(mount, (str, Path)):
        if workspace is None:
            raise ValueError("Mount YAML requires workspace to resolve its regions")
        import yaml
        from byorobotsim.sim.core.mount import load_robot_mounts
        declarations = yaml.safe_load(Path(mount).read_text())["robots"]
        if len(declarations) != 1:
            raise ValueError("Automatic preparation requires a single mounted robot")
        declaration = next(iter(declarations.values()))
        positions.update(declaration.get("initial_pose_rad", {}))
        mount = load_robot_mounts(robot, workspace, declaration["mounts"])
    if initial_joints is not None:
        positions.update(initial_joints)
    if isinstance(mount, dict):
        placement = validate_pose(mount)
    else:
        if workspace is None:
            raise ValueError("RobotMount requires workspace to resolve its frame")
        from byorobotsim.sim.core import JointPose
        from byorobotsim.sim.core.mount import primary_robot_mount, resolve_robot_mount
        from byorobotsim.sim.core.mount_initialization import solve_mount_pose
        mounts = tuple(mount) if isinstance(mount, (tuple, list)) else (mount,)
        primary = primary_robot_mount(mounts)
        if primary is None:
            raise ValueError("A primary mount is required")
        positions = dict(solve_mount_pose(robot, workspace, mounts, JointPose(positions)).positions_rad)
        position, quaternion = resolve_robot_mount(robot, workspace, primary)
        placement = validate_pose({"position": position, "quaternion_wxyz": quaternion})
    movable = [joint.id for joint in robot.joints if joint.type != "fixed"]
    active = list(active_joints) if active_joints is not None else [
        name for name in movable if name not in control.open_targets]
    mapping = dict(joint_map) if joint_map is not None else {name: name for name in active}
    if set(mapping) != set(active) or len(set(mapping.values())) != len(mapping):
        raise ValueError("joint_map must uniquely map exactly the active joints")
    registration_path = Path(gripper_registration) if gripper_registration is not None else GLORIA_REGISTRATION
    if not registration_path.is_file():
        raise FileNotFoundError(f"Prepare Gloria assets first (docs/manipulation_tools.md): {registration_path}")
    gripper_data = json.loads(registration_path.read_text())
    transform = np.asarray(gripper_data["frames"]["T_tool_grasp"])
    tool_from_grasp = pose(transform[:3, 3], transform[:3, :3])
    spec = {
        "asset_root": ".", "urdf": "robot.urdf", "base_link": robot.root_link,
        "tool_link": robot.module_links[(gripper, "tool0")], "gripper_id": "gloria_m",
        "active_joints": active, "default_joints": {name: positions[name] for name in active},
        "locked_joints": {name: positions[name] for name in movable if name not in active},
        "tool_from_grasp": tool_from_grasp,
        "collision_exclusions": sorted(sorted(pair) for pair in robot.excluded_collision_pairs),
    }
    from manipulation_tools.contracts import Register
    Register.model_validate(spec)
    for joint in robot.joints:
        if joint.type not in ("fixed", "continuous"):
            low, high = joint.control.position_limits
            if not low <= positions[joint.id] <= high:
                raise ValueError(f"Initial position outside limits: {joint.id}")
    patches = np.asarray(gripper_data["geometry"]["contact_patches"]["open"])
    metadata = {
        "gripper_id": "gloria_m", "joint_map": mapping, "tool_from_grasp": tool_from_grasp,
        "grasp_contact_center": patches.mean(axis=(0, 1)).tolist(),
        "grasp_max_width": float(abs(patches[0, :, 0].mean() - patches[1, :, 0].mean())),
    }
    digest = hashlib.sha256(_json({
        "version": EXPORT_VERSION, "name": robot.name,
        "links": [asdict(link) for link in robot.links],
        "joints": [asdict(joint) for joint in robot.joints],
        "registration": spec, "metadata": metadata,
    }).encode())
    for name, mesh in sorted(robot.meshes.items()):
        digest.update(_json(name).encode())
        for buffer in (mesh.vertices, mesh.faces):
            array = np.ascontiguousarray(buffer)
            digest.update(_json([array.shape, array.dtype.str]).encode())
            digest.update(array.tobytes())

    def build(directory):
        export_robot(robot, directory)
        (directory / "registration.json").write_text(_json(spec))
        (directory / "manipulation-metadata.json").write_text(_json(metadata))

    root = Path(cache_dir).expanduser().resolve()
    directory = _publish(root / "robots", digest.hexdigest(), build,
                         {"robot.urdf", "registration.json", "manipulation-metadata.json"}
                         | {f"meshes/{name}.obj" for name in robot.meshes})
    placement_key = hashlib.sha256(_json(placement).encode()).hexdigest()
    placement_directory = _publish(root / "mounts", placement_key,
                                   lambda path: (path / "placement.json").write_text(_json(placement)),
                                   {"placement.json"})
    return PreparedRobot(directory, placement_directory)
