"""Shared modular/MuJoCo conversion, robot caches, and static scene extraction."""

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

from ..geometry import pose as validate_pose
from .grippers import gripper_tool_link


GLORIA_REGISTRATION = (Path(__file__).resolve().parents[3] /
                       "manipulation_tools/data/grippers/generated/gloria_m/registration.json")
EXPORT_VERSION = 3


def pose(position, rotation):
    x, y, z, w = Rotation.from_matrix(np.asarray(rotation).reshape(3, 3)).as_quat()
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
    import trimesh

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
            limits = dict(effort=str(joint.control.max_effort), velocity='4')
            if joint.type != 'continuous':
                lo, hi = joint.control.position_limits
                limits.update(lower=str(lo), upper=str(hi))
            ET.SubElement(node, 'limit', **limits)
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


def prepare_robot(*, robot, mount=None, cache_dir="./.cache", workspace=None,
                  initial_joints=None, active_joints=None, joint_map=None,
                  gripper_registration=None, manipulation=None):
    """Resolve a metadata-described robot and cache its physical assets.

    ``robot`` accepts a compiled MujocoRobot, a benchmark-neutral RobotDescription
    (URDF plus explicit joint/tool metadata), a CompositeRobot, RobotSpec,
    modular YAML, imported embodiment YAML, installed arm ID, or URDF path.
    ``mount`` accepts a resolved world pose, RobotMount(s), or mount YAML path.
    Workspace-relative mounts require ``workspace``. Resolved robots may supply
    authored ``initial_joints``; live observations must not be used as defaults.
    """
    if isinstance(robot, MujocoRobot):
        if any(value is not None for value in (
                workspace, initial_joints, active_joints, joint_map, gripper_registration, manipulation)):
            raise ValueError("MujocoRobot contains its own joint and gripper configuration")
        with tempfile.TemporaryDirectory(prefix="mobilize-mujoco-") as temporary:
            description = describe_mujoco_robot(robot, temporary)
            return _prepare_description(description, mount=mount, cache_dir=cache_dir)
    if isinstance(robot, RobotDescription):
        if any(value is not None for value in (
                workspace, initial_joints, active_joints, joint_map, gripper_registration, manipulation)):
            raise ValueError("RobotDescription contains its own joint and gripper configuration")
        return _prepare_description(robot, mount=mount, cache_dir=cache_dir)

    from byorobotsim.sim.core import CompositeRobot, RobotSpec

    authored = {}
    if isinstance(robot, (str, Path)):
        import yaml
        source = Path(robot)
        document = yaml.safe_load(source.read_text()) if source.is_file() and source.suffix in {".yaml", ".yml"} else {}
        if isinstance(document, dict) and "modules" in document:
            robot = RobotSpec.from_yaml(source)
        else:
            from byorobotsim.sim.core import load_embodiment
            embodiment = load_embodiment(source)
            authored.update(embodiment.initial_pose_rad)
            if manipulation is None:
                manipulation = (document or {}).get("manipulation", {})
            robot = embodiment.robot
    if isinstance(robot, RobotSpec):
        authored.update(robot.initial_pose_rad)
        robot = CompositeRobot.from_spec(robot)
    if not isinstance(robot, CompositeRobot):
        raise TypeError("robot must be a CompositeRobot, RobotSpec, or embodiment path/ID")
    options = dict(manipulation or {})
    allowed = {"gripper", "gripper_id", "tool_link", "tool_from_grasp", "grasp_contact_center",
               "grasp_max_width", "grasp_collision_boxes"}
    if options.keys() - allowed:
        raise ValueError(f"Unknown manipulation metadata: {sorted(options.keys() - allowed)}")
    gripper = options.get("gripper")
    if gripper is None and len(robot.gripper_controls) == 1:
        gripper = next(iter(robot.gripper_controls))
    if gripper is None and len(robot.gripper_controls) > 1:
        raise ValueError("Select a gripper in manipulation metadata for Cartesian planning")
    if gripper is not None and gripper not in robot.gripper_controls:
        raise ValueError(f"Unknown gripper control: {gripper}")
    module = robot.voxel.modules.get(gripper) if robot.voxel is not None else None
    profile = getattr(module, "profile", None)
    gripper_id = options.get("gripper_id", profile or "unconfigured")
    default_tool_link = gripper_tool_link(robot, gripper) if gripper is not None else None
    tool_link = options.get("tool_link")
    if tool_link is None:
        if gripper is not None:
            tool_link = default_tool_link
        elif "tool" in robot.frames:
            tool_link = robot.frames["tool"].parent_link_id
        else:
            raise ValueError("Provide manipulation.tool_link for a robot without a gripper/tool frame")
    if tool_link not in {link.id for link in robot.links}:
        raise ValueError(f"Unknown tool link: {tool_link}")
    if (default_tool_link and tool_link != default_tool_link
            and "tool_from_grasp" not in options and gripper_registration is None):
        raise ValueError("Changing the tool link requires explicit tool_from_grasp calibration")
    if profile and gripper_id != profile and "tool_from_grasp" not in options and gripper_registration is None:
        raise ValueError("Changing the gripper asset requires explicit tool_from_grasp calibration")
    positions = dict(robot.joint_pose_zero().positions_rad)
    gripper_joints = set()
    for control in robot.gripper_controls.values():
        gripper_joints.update(control.open_targets)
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
        name for name in movable if name not in gripper_joints]
    if set(active) & gripper_joints or not set(active) <= set(movable):
        raise ValueError("Active arm joints must exist and exclude physical gripper joints")
    mapping = dict(joint_map) if joint_map is not None else {name: name for name in active}
    if set(mapping) != set(active) or len(set(mapping.values())) != len(mapping):
        raise ValueError("joint_map must uniquely map exactly the active joints")
    tool_from_grasp = pose([0, 0, 0], np.eye(3))
    contact_center = max_width = None
    # Legacy calibrated registrations and canonical module datasets are data
    # adapters, not eligibility checks. Imported hands provide explicit metadata.
    registration_path = Path(gripper_registration) if gripper_registration is not None else (
        GLORIA_REGISTRATION if profile == gripper_id == "gloria_m" and "tool_from_grasp" not in options else None)
    if registration_path is not None:
        gripper_data = json.loads(registration_path.read_text())
        if gripper_data.get("id") != gripper_id:
            raise ValueError("Gripper registration must match gripper_id")
        transform = np.asarray(gripper_data["frames"]["T_tool_grasp"])
        tool_from_grasp = pose(transform[:3, 3], transform[:3, :3])
        patches = np.asarray(gripper_data["geometry"]["contact_patches"]["open"])
        contact_center = patches.mean(axis=(0, 1)).tolist()
        max_width = float(abs(patches[0, :, 0].mean() - patches[1, :, 0].mean()))
    elif profile == gripper_id and robot.module_links.get((gripper, "world")) == tool_link:
        from byorobotsim.embodiment_data import embodiment_root
        config_path = embodiment_root() / "grippers" / profile / "config.json"
        if config_path.is_file():
            gripper_data = json.loads(config_path.read_text())
            # Width/contact heuristics apply only to calibrated parallel jaws.
            if gripper_data.get("type") == "parallel_2f":
                contact_center = gripper_data["sweep_volume"]["offset"]
                max_width = float(gripper_data["sweep_volume"]["extents"][0])
    if "tool_from_grasp" in options:
        tool_from_grasp = validate_pose(options["tool_from_grasp"])
    elif profile is None and "gripper_id" in options and registration_path is None:
        raise ValueError("Imported grasp assets require explicit manipulation.tool_from_grasp calibration")
    contact_center = options.get("grasp_contact_center", contact_center)
    max_width = options.get("grasp_max_width", max_width)
    spec = {
        "asset_root": ".", "urdf": "robot.urdf", "base_link": robot.root_link,
        "tool_link": tool_link, "gripper_id": gripper_id,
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
    metadata = {
        "gripper_id": gripper_id, "joint_map": mapping, "tool_from_grasp": tool_from_grasp,
        "grasp_contact_center": contact_center, "grasp_max_width": max_width,
        "grasp_enabled": bool(gripper is not None and (
            registration_path is not None or "tool_from_grasp" in options
            or (profile and robot.module_links.get((gripper, "world")) == tool_link))),
    }
    if "grasp_collision_boxes" in options:
        metadata["grasp_collision_boxes"] = options["grasp_collision_boxes"]
    from .config import ManipulationConfig
    ManipulationConfig(**metadata, kinematics_id="validation", world_from_base=placement)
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


@dataclass(frozen=True)
class RobotDescription:
    """Benchmark-neutral physical model; no simulator objects or live state.

    registration follows the manipulation service Register contract. Its URDF
    and referenced mesh/texture files must live inside asset_root. metadata uses
    ManipulationConfig fields: joint_map, gripper_id, tool_from_grasp and optional
    grasp dimensions. Defaults are authored rest poses, not reset observations.
    The caller can override world_from_base per episode without rebuilding assets.
    """

    registration: dict
    metadata: dict
    world_from_base: dict


def _prepare_description(description, *, mount, cache_dir):
    from manipulation_tools.contracts import Register
    from .config import ManipulationConfig

    registration = Register.model_validate(description.registration).model_dump(mode="json")
    source_root = Path(registration["asset_root"]).expanduser().resolve()

    def source_file(name):
        path = (source_root / name).resolve()
        if not path.is_relative_to(source_root) or not path.is_file():
            raise ValueError(f"Robot asset must be a file inside asset_root: {name}")
        return path

    source_urdf = source_file(registration["urdf"])
    root = ET.parse(source_urdf).getroot()
    if root.tag != "robot":
        raise ValueError("Expected a URDF robot element")
    links = {link.get("name") for link in root.findall("link")}
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    movable = {name for name, joint in joints.items() if joint.get("type") != "fixed"}
    active = set(registration["active_joints"])
    locked = set(registration["locked_joints"])
    if active | locked != movable:
        raise ValueError("Every movable URDF joint must be declared active or locked")
    if not {registration["base_link"], registration["tool_link"]} <= links:
        raise ValueError("base_link and tool_link must exist in the URDF")
    for name, value in (registration["default_joints"] | registration["locked_joints"]).items():
        limit = joints[name].find("limit")
        if joints[name].get("type") != "continuous":
            if limit is None or not float(limit.get("lower")) <= value <= float(limit.get("upper")):
                raise ValueError(f"Default position outside URDF limits: {name}")
    metadata = dict(description.metadata)
    placement = validate_pose(mount if mount is not None else description.world_from_base)
    config = ManipulationConfig(**metadata, kinematics_id="validation", world_from_base=placement)
    if set(config.joint_map) != active:
        raise ValueError("joint_map must uniquely map exactly the active joints")
    if config.gripper_id != registration["gripper_id"] or not (
                np.allclose(config.tool_from_grasp["position"], registration["tool_from_grasp"]["position"])
                and np.allclose(config.tool_from_grasp["quaternion_wxyz"],
                                registration["tool_from_grasp"]["quaternion_wxyz"])):
        raise ValueError("Registration and metadata must agree on gripper and grasp frame")
    assets = {}
    for element in [*root.iter("mesh"), *root.iter("texture")]:
        name = element.get("filename")
        if not name or "://" in name:
            raise ValueError("Resolve package/remote URDF asset references before preparation")
        path = source_file(str((source_urdf.parent / name).relative_to(source_root)))
        data = path.read_bytes()
        destination = "assets/" + hashlib.sha256(data).hexdigest() + path.suffix
        assets[destination] = data
        element.set("filename", destination)
    ET.indent(root, space="    ")
    assets["robot.urdf"] = ET.tostring(root, encoding="utf-8")
    registration.update(asset_root=".", urdf="robot.urdf")
    assets["registration.json"] = _json(registration).encode()
    assets["manipulation-metadata.json"] = _json(metadata).encode()
    digest = hashlib.sha256(_json({"version": EXPORT_VERSION}).encode())
    for name, data in sorted(assets.items()):
        digest.update(_json([name, hashlib.sha256(data).hexdigest()]).encode())

    def build(directory):
        for name, data in assets.items():
            path = directory / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_bytes(data)

    cache = Path(cache_dir).expanduser().resolve()
    directory = _publish(cache / "robots", digest.hexdigest(), build, set(assets))
    placement_key = hashlib.sha256(_json(placement).encode()).hexdigest()
    placement_directory = _publish(cache / "mounts", placement_key,
                                   lambda path: (path / "placement.json").write_text(_json(placement)),
                                   {"placement.json"})
    return PreparedRobot(directory, placement_directory)


@dataclass(frozen=True)
class MujocoRobot:
    """Compiled robot plus explicit benchmark semantics for shared preparation.

    Accepts modern MjModel or robosuite's legacy model wrapper. Defaults and
    locked joints are authored poses; world placement is supplied separately.
    metadata follows RobotDescription and declares the gripper/grasp frame.
    """

    model: object
    root_body: str
    tool_site: str
    active_joints: list
    default_joints: dict
    locked_joints: dict
    metadata: dict
    world_from_base: dict
    visual_groups: set | None = None


def describe_mujoco_robot(robot, directory):
    """Convert compiled geometry to a portable description inside a worker.

    Only NumPy/SciPy are required here. Service validation and persistent caching
    happen through prepare_robot, either locally or after the worker handoff.
    """
    registration, movable = export_mujoco_robot(
        robot.model, robot.root_body, robot.tool_site, directory,
        visual_groups=robot.visual_groups,
    )
    if set(movable) != set(robot.active_joints) | set(robot.locked_joints):
        raise ValueError("Robot export has undeclared movable joints")
    if set(robot.active_joints) & set(robot.locked_joints):
        raise ValueError("Active and locked joints must be disjoint")
    if set(robot.default_joints) != set(robot.active_joints):
        raise ValueError("Defaults must declare exactly the active joints")
    registration.update(
        gripper_id=robot.metadata["gripper_id"], active_joints=list(robot.active_joints),
        default_joints=dict(robot.default_joints), locked_joints=dict(robot.locked_joints),
        tool_from_grasp=robot.metadata["tool_from_grasp"],
    )
    return RobotDescription(registration, dict(robot.metadata), validate_pose(robot.world_from_base))


def _mujoco_id(model, kind, name):
    lookup = getattr(model, kind + "_name2id", None)
    index = lookup(name) if lookup is not None else getattr(model, kind)(name).id
    if index < 0:
        raise ValueError(f"Unknown MuJoCo {kind}: {name}")
    return int(index)


def _mujoco_name(model, kind, index):
    lookup = getattr(model, kind + "_id2name", None)
    name = lookup(index) if lookup is not None else getattr(model, kind)(index).name
    if not name:
        raise ValueError(f"MuJoCo robot {kind} {index} must have a name")
    return name


def _origin(node, position, quaternion):
    w, x, y, z = quaternion
    rpy = Rotation.from_quat([x, y, z, w]).as_euler("xyz")
    ET.SubElement(node, "origin", xyz=" ".join(map(str, position)), rpy=" ".join(map(str, rpy)))


def export_mujoco_robot(model, root_body, tool_site, directory, *, visual_groups=None):
    """Export robot geometry, with renderer-selected groups used for visuals.

    Collision participation is independent of visual visibility. None includes
    every group; benchmark adapters should pass their renderer's visible groups.
    """
    directory = Path(directory)
    (directory / "meshes").mkdir(parents=True, exist_ok=True)
    root_id = _mujoco_id(model, "body", root_body)
    included = {root_id}
    for body in range(root_id + 1, model.nbody):
        if int(model.body_parentid[body]) in included:
            included.add(body)
    root = ET.Element("robot", name=root_body)
    exclusions = []
    joint_names = []

    def fixed(name, parent, child, position, quaternion):
        joint = ET.SubElement(root, "joint", name=name, type="fixed")
        ET.SubElement(joint, "parent", link=parent)
        ET.SubElement(joint, "child", link=child)
        _origin(joint, position, quaternion)
        exclusions.append([parent, child])

    for body in sorted(included):
        name = _mujoco_name(model, "body", body)
        link = ET.SubElement(root, "link", name=name)
        count = int(model.body_jntnum[body])
        if body == root_id:
            if count:
                raise ValueError("Only fixed-base robots are supported by this exporter")
        else:
            parent = _mujoco_name(model, "body", int(model.body_parentid[body]))
            if count > 1:
                raise ValueError("Multiple joints on a MuJoCo body require an explicit URDF adapter")
            if count == 0:
                fixed(name + "_fixed", parent, name, model.body_pos[body], model.body_quat[body])
            else:
                j = int(model.body_jntadr[body])
                joint_type = {2: "prismatic", 3: "revolute"}.get(int(model.jnt_type[j]))
                if joint_type is None or model.qpos0[model.jnt_qposadr[j]] != 0:
                    raise ValueError("Only zero-reference hinge/slide joints are supported")
                jname = _mujoco_name(model, "joint", j)
                joint_names.append(jname)
                pivot = name + "_joint_frame"
                ET.SubElement(root, "link", name=pivot)
                limited = bool(model.jnt_limited[j])
                if joint_type == "prismatic" and not limited:
                    raise ValueError("Unbounded prismatic joints need explicit limits")
                joint = ET.SubElement(root, "joint", name=jname,
                                      type=joint_type if limited else "continuous")
                ET.SubElement(joint, "parent", link=parent)
                ET.SubElement(joint, "child", link=pivot)
                w, x, y, z = model.body_quat[body]
                rotation = Rotation.from_quat([x, y, z, w]).as_matrix()
                anchor = model.jnt_pos[j]
                _origin(joint, model.body_pos[body] + rotation @ anchor, model.body_quat[body])
                ET.SubElement(joint, "axis", xyz=" ".join(map(str, model.jnt_axis[j])))
                lo, hi = model.jnt_range[j]
                ET.SubElement(joint, "limit", lower=str(lo), upper=str(hi), effort="100", velocity="4")
                fixed(name + "_offset", pivot, name, -anchor, [1, 0, 0, 0])
                exclusions.extend([[parent, pivot], [parent, name]])
        for g in range(int(model.body_geomadr[body]), int(model.body_geomadr[body] + model.body_geomnum[body])):
            kind = int(model.geom_type[g])
            size = model.geom_size[g]
            mesh = None
            if kind == 7:
                mesh = export_mujoco_mesh(model, int(model.geom_dataid[g]), directory)
            if kind not in (2, 3, 5, 6, 7):
                raise ValueError("Unsupported robot geom type: " + str(kind))
            tags = ["visual"] if visual_groups is None or int(model.geom_group[g]) in visual_groups else []
            if model.geom_contype[g] or model.geom_conaffinity[g]:
                tags.append("collision")
            for tag in tags:
                # Capsules are exactly a cylinder plus two spherical end caps.
                offsets = [0, -size[1], size[1]] if kind == 3 else [0]
                for component, offset in enumerate(offsets):
                    element = ET.SubElement(link, tag, name="geom_{}_{}".format(g, component))
                    w, x, y, z = model.geom_quat[g]
                    rotation = Rotation.from_quat([x, y, z, w]).as_matrix()
                    position = model.geom_pos[g] + rotation @ np.array([0, 0, offset])
                    _origin(element, position, model.geom_quat[g])
                    geometry = ET.SubElement(element, "geometry")
                    if kind == 7:
                        ET.SubElement(geometry, "mesh", filename=(
                            export_mujoco_mesh(model, int(model.geom_dataid[g]), directory, convex=True)
                            if tag == "collision" else mesh))
                    elif kind == 6:
                        ET.SubElement(geometry, "box", size=" ".join(str(2 * v) for v in size))
                    elif kind == 2 or component:
                        ET.SubElement(geometry, "sphere", radius=str(size[0]))
                    else:
                        ET.SubElement(geometry, "cylinder", radius=str(size[0]), length=str(2 * size[1]))
                    if tag == "visual":
                        material = ET.SubElement(element, "material", name="material_" + str(g))
                        ET.SubElement(material, "color", rgba=" ".join(map(str, visual_rgba(model, g))))
    site = _mujoco_id(model, "site", tool_site)
    if int(model.site_bodyid[site]) not in included:
        raise ValueError("Tool site is outside the robot subtree")
    tool_link = "benchmark_tool"
    ET.SubElement(root, "link", name=tool_link)
    fixed("benchmark_tool_fixed", _mujoco_name(model, "body", int(model.site_bodyid[site])), tool_link,
          model.site_pos[site], model.site_quat[site])
    for index in range(model.nexclude):
        signature = int(model.exclude_signature[index])
        first, second = signature >> 16, signature & 65535
        if first in included and second in included:
            exclusions.append([_mujoco_name(model, "body", first), _mujoco_name(model, "body", second)])
    ET.indent(root, space="    ")
    ET.ElementTree(root).write(directory / "robot.urdf", encoding="unicode")
    return {"asset_root": str(directory.resolve()), "urdf": "robot.urdf",
            "base_link": root_body, "tool_link": tool_link,
            "collision_exclusions": exclusions}, joint_names


def export_mujoco_mesh(model, mesh_id, directory, convex=False):
    """Compiled mesh vertices already include MuJoCo asset scale/frame changes."""
    mesh = "meshes/mesh_" + str(mesh_id) + (".collision.obj" if convex else ".obj")
    path = Path(directory) / mesh
    if not path.exists():
        path.parent.mkdir(parents=True, exist_ok=True)
        vstart, fstart = model.mesh_vertadr[mesh_id], model.mesh_faceadr[mesh_id]
        vertices = model.mesh_vert[vstart:vstart + model.mesh_vertnum[mesh_id]]
        faces = model.mesh_face[fstart:fstart + model.mesh_facenum[mesh_id]]
        if convex:
            from scipy.spatial import ConvexHull
            hull = ConvexHull(vertices)
            faces = hull.simplices.copy()
            # Orient the hull outward for downstream collision sphere fitting.
            for i, face in enumerate(faces):
                a, b, c = vertices[face]
                if np.dot(np.cross(b - a, c - a), hull.equations[i, :3]) < 0:
                    faces[i] = face[::-1]
        with path.open("w") as stream:
            for vertex in vertices:
                stream.write("v " + " ".join(map(str, vertex)) + "\n")
            for face in faces:
                stream.write("f " + " ".join(str(int(i) + 1) for i in face) + "\n")
    return mesh


def mujoco_static_obstacles(model, data, robot_root, directory):
    """Only fixed world descendants; exclude robot, free objects, moving links.

    Infinite planes are omitted. Cylinders/capsules use conservative boxes.
    """
    fixed = {0}
    robot = _mujoco_id(model, "body", robot_root)
    for body in range(1, model.nbody):
        if body != robot and int(model.body_parentid[body]) in fixed and model.body_jntnum[body] == 0:
            fixed.add(body)
    obstacles = []
    for geom in range(model.ngeom):
        if int(model.geom_bodyid[geom]) not in fixed or not (model.geom_contype[geom] or model.geom_conaffinity[geom]):
            continue
        kind = int(model.geom_type[geom])
        if kind == 0:
            continue
        item = {"name": "fixed_geom_" + str(geom), "pose": pose(data.geom_xpos[geom], data.geom_xmat[geom])}
        size = model.geom_size[geom]
        if kind == 2:
            item.update(kind="sphere", radius=float(size[0]))
        elif kind in (3, 5, 6):
            dimensions = (2 * size if kind == 6 else
                          2 * np.array([size[0], size[0], size[1] + (size[0] if kind == 3 else 0)]))
            item.update(kind="box", dimensions=dimensions.tolist())
        elif kind == 7:
            item.update(kind="mesh", asset_root=str(Path(directory).resolve()),
                        mesh=export_mujoco_mesh(model, int(model.geom_dataid[geom]), directory, convex=True))
        else:
            raise ValueError("Unsupported fixed collision geometry: " + str(kind))
        obstacles.append(item)
    if len(obstacles) > 128:
        raise ValueError("Static scene exceeds service capacity; provide a simplified authored scene")
    return obstacles


def mujoco_tool_from_gripper(model, root_body, tool_site):
    """Authored rigid transform; never hash noisy episode FK into robot assets."""
    site = _mujoco_id(model, "site", tool_site)
    body = int(model.site_bodyid[site])
    root = _mujoco_id(model, "body", root_body)

    def transform(position, quaternion):
        result = np.eye(4)
        result[:3, :3] = Rotation.from_quat(np.roll(quaternion, -1)).as_matrix()
        result[:3, 3] = position
        return result

    grasp_from_tool = transform(model.site_pos[site], model.site_quat[site])
    while body != root:
        if body == 0 or model.body_jntnum[body]:
            raise ValueError("Tool site must be rigidly attached to the gripper root")
        grasp_from_tool = transform(model.body_pos[body], model.body_quat[body]) @ grasp_from_tool
        body = int(model.body_parentid[body])
    inverse = np.linalg.inv(grasp_from_tool)
    return pose(inverse[:3, 3], inverse[:3, :3])


def visual_rgba(model, geom):
    """Resolve MuJoCo material color, including an explicit geom RGBA override.

    MuJoCo uses material RGBA when geom RGBA retains its default value. URDF
    carries diffuse RGBA; MuJoCo-specific shininess/reflectance have no URDF
    equivalent and remain subject to the viewer's lighting model.
    """
    color = np.asarray(model.geom_rgba[geom])
    material = int(model.geom_matid[geom])
    default = np.asarray([0.5, 0.5, 0.5, 1.0], dtype=color.dtype)
    if material >= 0 and np.array_equal(color, default):
        return model.mat_rgba[material]
    return color
