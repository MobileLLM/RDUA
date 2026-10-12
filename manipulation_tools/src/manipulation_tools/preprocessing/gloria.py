"""Prepare Gloria geometry in metres; no simulator or GPU imports required.

Inner sweep-box construction follows GraspGenX's gripper_config_wizard.py
(estimate_inner_sweep_volume at b942909), using inspected opposing distal
contact patches instead of whole-link boxes or its overlapping-finger fallback.
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile
import warnings
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import trimesh
from shapely.geometry import Polygon, box
from shapely.ops import unary_union

VERSION = 1
JOINT_MAP = {"joint1": "left_jaw", "joint2": "right_jaw"}
T_GRASP_BASE = np.array([[0., 0., 1., 0.], [0., -1., 0., 0.],
                         [1., 0., 0., 0.], [0., 0., 0., 1.]])


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def transform(origin: dict) -> np.ndarray:
    result = np.eye(4)
    result[:3, 3] = origin.get("position_m", [0., 0., 0.])
    w, x, y, z = origin.get("quaternion_wxyz", [1., 0., 0., 0.])
    q = np.array([x, y, z, w])
    if not np.isfinite(result).all() or not np.isfinite(q).all() or not np.isclose(q @ q, 1.):
        raise ValueError("Invalid manifest transform")
    result[:3, :3] = Rotation.from_quat(q).as_matrix()
    return result


def link_transforms(manifest: dict, configuration: dict) -> dict[str, np.ndarray]:
    """Manifest FK relative to raw base, including the simulator adapter."""
    joints = {j["id"]: j for j in manifest["joints"]}
    poses = {"base_link": np.eye(4), "adapter": np.linalg.inv(transform(joints["adapter_fixed"]["origin"]))}
    for name in ("left_jaw", "right_jaw", "tool0_fixed"):
        joint = joints[name]
        pose = transform(joint["origin"])
        if joint["type"] == "prismatic":
            translation = np.eye(4)
            translation[:3, 3] = np.array(joint["axis"]) * configuration[name]
            pose = pose @ translation
        poses[joint["child"]] = pose
    return poses


def inspect_source(source: Path) -> tuple[dict, dict, float]:
    manifest = json.loads((source / "manifest.json").read_text())
    if manifest["profile_id"] != "gloria_m" or manifest["root_link"] != "adapter":
        raise ValueError("Expected Gloria M with adapter root")
    if set(manifest["links"]) != {"adapter", "base_link", "link1", "link2", "tool0"}:
        raise ValueError("Unsupported Gloria link structure")
    joints = {j["id"]: j for j in manifest["joints"]}
    if set(joints) != {"adapter_fixed", "left_jaw", "right_jaw", "tool0_fixed"}:
        raise ValueError("Unsupported Gloria joint structure")
    expected_edges = {"adapter_fixed": ("adapter", "base_link"), "left_jaw": ("base_link", "link1"),
                      "right_jaw": ("base_link", "link2"), "tool0_fixed": ("base_link", "tool0")}
    for name, joint in joints.items():
        if (joint["parent"], joint["child"]) != expected_edges[name]:
            raise ValueError("Unsupported Gloria joint topology")
        transform(joint["origin"])
        if name in ("adapter_fixed", "tool0_fixed") and joint["type"] != "fixed":
            raise ValueError("Adapter and tool frames must be fixed")
    raw = ET.parse(source / "urdf/Gloria_M.urdf").getroot()
    raw_joints = {j.get("name"): j for j in raw.findall("joint")}
    if set(raw_joints) != {"joint1", "joint2", "tool0_fixed_joint"}:
        raise ValueError("Unsupported raw URDF joint structure")
    for link in raw.findall("link"):
        if link.get("name") == "tool0":
            continue  # Its virtual sphere is a visual marker, not physical geometry.
        expected_mesh = (source / manifest["links"][link.get("name")]["mesh"]).resolve()
        for kind in ("visual", "collision"):
            elements = link.findall(kind)
            if len(elements) != 1:
                raise ValueError("Expected one mesh per raw Gloria link")
            element = elements[0]
            mesh = element.find("geometry/mesh")
            if mesh is None or (source / "urdf" / mesh.get("filename")).resolve() != expected_mesh:
                raise ValueError("URDF/manifest geometry disagree")
            origin = element.find("origin")
            if origin is not None and (not np.allclose(np.fromstring(origin.get("xyz", "0 0 0"), sep=" "), 0.)
                                       or not np.allclose(np.fromstring(origin.get("rpy", "0 0 0"), sep=" "), 0.)):
                raise ValueError("Unsupported raw mesh transform")
    errors = []
    for original, logical in JOINT_MAP.items():
        joint = raw_joints[original]
        expected = joints[logical]
        if joint.get("type") != "prismatic" or expected["type"] != "prismatic":
            raise ValueError("Gloria jaw joints must be prismatic")
        if joint.find("parent").get("link") != expected["parent"] or joint.find("child").get("link") != expected["child"]:
            raise ValueError("URDF/manifest joint links disagree")
        axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
        limits = [float(joint.find("limit").get(k)) for k in ("lower", "upper")]
        if not np.allclose(axis, expected["axis"]) or not np.isclose(np.linalg.norm(axis), 1.) or not np.allclose(limits, expected["limits_m"]):
            raise ValueError("URDF/manifest axes or limits disagree")
        for state in ("open", "closed"):
            value = manifest["grip"][state][logical]
            if not np.isfinite(value) or not limits[0] <= value <= limits[1]:
                raise ValueError("Jaw state outside joint limits")
        origin = joint.find("origin")
        T = np.eye(4)
        T[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
        T[:3, :3] = Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" ")).as_matrix()
        error = float(np.max(np.abs(T - transform(expected["origin"]))))
        if error > 1e-5:
            raise ValueError("URDF/manifest joint origins disagree")
        errors.append(error)
    raw_tool = raw_joints["tool0_fixed_joint"]
    if not np.allclose(np.fromstring(raw_tool.find("origin").get("xyz"), sep=" "), joints["tool0_fixed"]["origin"]["position_m"]):
        raise ValueError("URDF/manifest tool0 disagree")
    paths = {"manifest.json", "urdf/Gloria_M.urdf"}
    for link in manifest["links"].values():
        if "mesh" in link:
            paths.add(link["mesh"])
        for visual in link.get("visual_meshes", []):
            paths.add(visual["mesh"])
    for mesh in raw.iter("mesh"):
        scale = np.fromstring(mesh.get("scale", "1 1 1"), sep=" ")
        if scale.shape != (3,) or not np.allclose(scale, 1.):
            raise ValueError("Expected metre-scale source meshes")
        path = (source / "urdf" / mesh.get("filename")).resolve()
        if not path.is_file():
            raise ValueError(f"Missing URDF mesh: {path}")
        # Include every raw URDF dependency in provenance, even if manifest changes.
        paths.add(os.path.relpath(path, source))
    hashes = {name: sha256(source / name) for name in sorted(paths)}
    for link in manifest["links"].values():
        if "mesh" in link:
            mesh = trimesh.load(source / link["mesh"], force="mesh")
            if not np.isfinite(mesh.vertices).all() or not 0.001 < mesh.extents.max() < 0.5:
                raise ValueError("Unexpected mesh coordinates/scale")
    return manifest, hashes, max(errors)


def state_meshes(source: Path, manifest: dict, cfg: dict, visual: bool = False) -> dict[str, trimesh.Trimesh]:
    poses = link_transforms(manifest, cfg)
    result = {}
    for name, link in manifest["links"].items():
        if "mesh" not in link:
            continue
        meshes = link.get("visual_meshes", [{"mesh": link["mesh"]}]) if visual else [{"mesh": link["mesh"]}]
        result[name] = trimesh.util.concatenate([trimesh.load(source / item["mesh"], force="mesh") for item in meshes])
        result[name].apply_transform(T_GRASP_BASE @ poses[name])
    return result


def contact_patch(mesh: trimesh.Trimesh, positive: bool, palm_z: float) -> np.ndarray:
    """Inscribed rectangle on the inward planar distal pad, excluding bevels."""
    inward = -1 if positive else 1
    plane = mesh.bounds[0 if positive else 1, 0]
    mask = ((mesh.face_normals[:, 0] * inward > 0.999)
            & (np.abs(mesh.triangles_center[:, 0] - plane) < 1e-6))
    faces = mesh.triangles[mask]
    if len(faces) == 0:
        raise ValueError("No opposing planar finger surface")
    polygon = unary_union([Polygon(triangle[:, 1:]) for triangle in faces])
    y0, z0, y1, z1 = polygon.bounds
    # Keep the distal 20 mm, clear the palm by 2 mm, and inset the tip by 0.5 mm.
    lower = max(z1 - 0.020, palm_z + 0.002)
    upper = z1 - 0.0005
    if upper <= lower:
        raise ValueError("No contact region clear of palm")
    center = (y0 + y1) / 2
    half_width = (y1 - y0) / 2
    for _ in range(100):
        rectangle = box(center - half_width, lower, center + half_width, upper)
        if polygon.buffer(1e-9).covers(rectangle):
            break
        half_width *= 0.95
    else:
        raise ValueError("Could not inscribe contact pad rectangle")
    if half_width < 0.001:
        raise ValueError("Contact patch too narrow")
    return np.array([[plane, center - half_width, lower], [plane, center + half_width, upper]])


def inner_box(patches: list[np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
    """Wizard inner gap along X; shared pad overlap along Y/Z (conservative)."""
    patches = sorted(patches, key=lambda b: b[0, 0])
    lower = np.array([patches[0][1, 0], max(p[0, 1] for p in patches), max(p[0, 2] for p in patches)])
    upper = np.array([patches[1][0, 0], min(p[1, 1] for p in patches), min(p[1, 2] for p in patches)])
    if np.any(upper <= lower):
        raise ValueError("Opposing finger patches have no positive inner volume")
    return upper - lower, (upper + lower) / 2


def write_urdf(manifest: dict, destination: Path, mounted: bool) -> None:
    """Export manifest physics, naming and frames; native URDF roots at base_link."""
    robot = ET.Element("robot", name="gloria_m")
    reverse = {v: k for k, v in JOINT_MAP.items()}
    def origin(parent, T):
        # At +/- pi/2 pitch, multiple Euler triples encode the same rotation.
        # scipy's chosen representation is verified by exported-URDF FK tests.
        with warnings.catch_warnings():
            warnings.filterwarnings("ignore", message="Gimbal lock detected.*")
            rpy = Rotation.from_matrix(T[:3, :3]).as_euler("xyz")
        ET.SubElement(parent, "origin", xyz=" ".join(map(str, T[:3, 3])),
                      rpy=" ".join(map(str, rpy)))
    for name, data in manifest["links"].items():
        link = ET.SubElement(robot, "link", name=name)
        inertial = ET.SubElement(link, "inertial")
        T = np.eye(4); T[:3, 3] = data["center_of_mass_m"]
        origin(inertial, T)
        ET.SubElement(inertial, "mass", value=str(data["mass_kg"]))
        ET.SubElement(inertial, "inertia", **dict(zip(
            ["ixx", "ixy", "ixz", "iyy", "iyz", "izz"], map(str, data["inertia_kg_m2"]))))
        if "mesh" in data:
            for kind in ("visual", "collision"):
                items = data.get("visual_meshes", [{"mesh": data["mesh"]}]) if kind == "visual" else [{"mesh": data["mesh"]}]
                for item in items:
                    geom = ET.SubElement(ET.SubElement(link, kind), "geometry")
                    ET.SubElement(geom, "mesh", filename=item["mesh"])
    for data in manifest["joints"]:
        name = data["id"] if mounted else reverse.get(data["id"], data["id"])
        joint = ET.SubElement(robot, "joint", name=name, type=data["type"])
        parent, child = data["parent"], data["child"]
        T = transform(data["origin"])
        if not mounted and name == "adapter_fixed":
            parent, child, T = child, parent, np.linalg.inv(T)
        ET.SubElement(joint, "parent", link=parent)
        ET.SubElement(joint, "child", link=child)
        origin(joint, T)
        if data["type"] == "prismatic":
            ET.SubElement(joint, "axis", xyz=" ".join(map(str, data["axis"])))
            ET.SubElement(joint, "limit", lower=str(data["limits_m"][0]), upper=str(data["limits_m"][1]),
                          effort=str(manifest["controller"]["max_force_n"]), velocity="10")
    ET.indent(robot, space="    ")
    ET.ElementTree(robot).write(destination, encoding="utf-8", xml_declaration=True)


def preview(states: dict, sweeps: dict, output: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    fig, axes = plt.subplots(2, 3, figsize=(13, 8))
    for column, (name, meshes) in enumerate(states.items()):
        for row, (u, v) in enumerate(((0, 2), (1, 2))):
            ax = axes[row, column]
            for link, mesh in meshes.items():
                color = {"link1": "#e89c32", "link2": "#268bbd"}.get(link, "#777777")
                ax.scatter(mesh.vertices[:, u], mesh.vertices[:, v], s=0.12, color=color, rasterized=True)
            if name in sweeps:
                extent, offset = sweeps[name]
                ax.add_patch(Rectangle((offset[u]-extent[u]/2, offset[v]-extent[v]/2), extent[u], extent[v],
                                       facecolor="#67c992", alpha=.35, edgecolor="#14643a"))
            ax.set(xlim=(-.095, .095), ylim=(-.02, .15), xlabel=f"{'xyz'[u]} (m)", ylabel="z approach (m)", title=name)
            ax.set_aspect("equal"); ax.grid(alpha=.2)
    fig.suptitle("Gloria M canonical frame: X closing, Z approach | green: inner fingertip volume")
    fig.tight_layout(); fig.savefig(output, dpi=160); plt.close(fig)


def prepare(source: Path, output: Path) -> dict:
    source, output = source.resolve(), output.resolve()
    if output == source or output.is_relative_to(source) or source.is_relative_to(output):
        raise ValueError("Output must be separate from source assets")
    manifest, hashes, raw_error = inspect_source(source)
    fingerprint = hashlib.sha256(json.dumps({"version": VERSION, "source": hashes, "code": sha256(Path(__file__))}, sort_keys=True).encode()).hexdigest()
    if output.exists():
        metadata_path = output / "registration.json"
        if not metadata_path.is_file():
            raise ValueError("Refusing to replace an unmanaged output directory")
        old = json.loads(metadata_path.read_text())
        if old.get("id") != "gloria_m":
            raise ValueError("Output belongs to another gripper")
        for name, digest in old["artifacts"].items():
            if not (output / name).is_file() or sha256(output / name) != digest:
                raise ValueError(f"Generated output was edited or removed: {name}; preserve it and choose a new output directory")
        if old["fingerprint"] == fingerprint:
            return old
        extra = {str(p.relative_to(output)) for p in output.rglob("*") if p.is_file()} - set(old["artifacts"]) - {"registration.json"}
        if extra:
            raise ValueError(f"Output contains unrecognized files; refusing to rebuild: {sorted(extra)}")
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".gloria-", dir=output.parent) as temporary:
        work = Path(temporary)
        packaged = json.loads(json.dumps(manifest))
        # Copy external adapter and all visual/collision dependencies, with unique names.
        copied = {}
        for link in packaged["links"].values():
            for item in [link, *link.get("visual_meshes", [])]:
                if "mesh" in item:
                    original = item["mesh"]
                    name = "meshes/" + hashlib.sha256(original.encode()).hexdigest()[:10] + "_" + Path(original).name
                    (work / "meshes").mkdir(exist_ok=True)
                    shutil.copy2(source / original, work / name)
                    item["mesh"] = name
                    copied[original] = name
        (work / "manifest.json").write_text(json.dumps(packaged, indent=4) + "\n")
        (work / "source.urdf.txt").write_bytes((source / "urdf/Gloria_M.urdf").read_bytes())
        write_urdf(packaged, work / "gripper.urdf", mounted=False)
        write_urdf(packaged, work / "mounted.urdf", mounted=True)
        configurations = {"open": manifest["grip"]["open"], "half": {
            name: (manifest["grip"]["open"][name] + manifest["grip"]["closed"][name]) / 2 for name in JOINT_MAP.values()},
            "closed": manifest["grip"]["closed"]}
        states = {name: state_meshes(source, manifest, cfg) for name, cfg in configurations.items()}
        sweeps, patches = {}, {}
        for name in ("open", "half"):
            meshes = states[name]
            pads = [contact_patch(meshes[link], positive, meshes["base_link"].bounds[1, 2])
                    for link, positive in (("link1", True), ("link2", False))]
            sweeps[name] = inner_box(pads)
            patches[name] = [pad.tolist() for pad in pads]
        if not np.isclose(sweeps["open"][0][0] - sweeps["half"][0][0], .05, atol=1e-6):
            raise ValueError("Unexpected Gloria jaw travel")
        for name, meshes in states.items():
            merged = trimesh.util.concatenate(list(meshes.values()))
            merged.export(work / f"collision_{name}.obj")
        shutil.copy2(work / "collision_open.obj", work / "coll_mesh.obj")
        visual = trimesh.util.concatenate(list(state_meshes(source, manifest, configurations["open"], visual=True).values()))
        visual.export(work / "vis_mesh.obj")
        points = {}
        for i, name in enumerate(("open", "closed")):
            mesh = trimesh.util.concatenate(list(states[name].values()))
            samples, _ = trimesh.sample.sample_surface(mesh, 10500, seed=42+i)
            points["close" if name == "closed" else name] = samples.tolist()
        (work / "points.json").write_text(json.dumps(points))
        extent, center = sweeps["open"]; extent2, center2 = sweeps["half"]
        cfg = {"open": {raw: configurations["open"][logical] for raw, logical in JOINT_MAP.items()},
               "close": {raw: configurations["closed"][logical] for raw, logical in JOINT_MAP.items()},
               "fingertip": center.tolist(), "sweep_volume": {"extents": extent.tolist(), "offset": center.tolist(),
               "extents2": extent2.tolist(), "offset2": center2.tolist()}, "links": list(manifest["links"]),
               "standoff": [0., 0.], "symmetric": False, "type": "parallel_2f", "bbox": visual.bounds.tolist(),
               "base_rotation": T_GRASP_BASE.tolist()}
        (work / "config.json").write_text(json.dumps(cfg, indent=4) + "\n")
        preview(states, sweeps, work / "preview.png")
        poses = link_transforms(manifest, configurations["open"])
        metadata = {"id": "gloria_m", "preprocessing_version": VERSION, "fingerprint": fingerprint,
                    "source_hashes": hashes, "joint_mapping": JOINT_MAP, "units": {"length": "metres", "angle": "radians"},
                    "frames": {"convention": "T_A_B is pose of B in A", "T_grasp_base": T_GRASP_BASE.tolist(),
                               "T_grasp_adapter": (T_GRASP_BASE @ poses["adapter"]).tolist(),
                               "T_grasp_tool": (T_GRASP_BASE @ poses["tool0"]).tolist(),
                               "T_tool_grasp": (np.linalg.inv(poses["tool0"]) @ np.linalg.inv(T_GRASP_BASE)).tolist()},
                    "mount": manifest["mount"], "raw_urdf_manifest_transform_max_error": raw_error,
                    "geometry": {"contact_patches": patches, "contact_policy": "Finger/object contact intended; palm/adapter/environment contact forbidden",
                                 "sweep_method": "Opposing distal planar pad rectangles; X inner gap and Y/Z intersection",
                                 "closed_gap_m": float(states["closed"]["link1"].bounds[0, 0] - states["closed"]["link2"].bounds[1, 0])},
                    "supported_conditioning": ["sweep_volume_v2"],
                    "unsupported_caches": ["TSDF", "trained pointnet VAE"],
                    "mesh_sources": copied,
                    "artifacts": {str(p.relative_to(work)): sha256(p) for p in sorted(work.rglob("*")) if p.is_file()}}
        (work / "registration.json").write_text(json.dumps(metadata, indent=4) + "\n")
        # Replacement only after generation and verification; keep old bundle on failure.
        backup = output.with_name(output.name + ".previous")
        if backup.exists():
            raise ValueError(f"Previous backup exists; inspect it before rebuilding: {backup}")
        if output.exists():
            output.rename(backup)
        try:
            work.rename(output)
        except BaseException:
            if backup.exists():
                backup.rename(output)
            raise
        if backup.exists():
            shutil.rmtree(backup)
    return metadata


def register(output: Path, native_root: Path, registry: Path) -> None:
    """Use GraspGenX's existing asset-root lookup, preserving standard grippers."""
    assets = native_root / "gripper_descriptions/assets/x_grippers"
    if not (assets / "franka_panda/config.json").is_file():
        raise ValueError("Fetch standard gripper assets before registering Gloria")
    target = assets / "gloria_m"
    if target.is_symlink() and target.resolve() == output.resolve():
        pass
    elif target.exists() or target.is_symlink():
        raise ValueError(f"Native Gloria registration already exists elsewhere: {target}")
    else:
        target.symlink_to(output.resolve(), target_is_directory=True)
    entries = json.loads(registry.read_text()) if registry.exists() else {}
    entries["gloria_m"] = {"bundle": str(output.resolve()), "registration": str((output / "registration.json").resolve())}
    registry.parent.mkdir(parents=True, exist_ok=True)
    registry.write_text(json.dumps(entries, indent=4) + "\n")
