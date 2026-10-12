"""Reconstruct objects and replay learned Gloria grasps without Gymnasium.

Uses real articulated gripper meshes and gains. Objects are supported while
closing, then released, lifted 12 cm and held. This isolates grasp retention
from arm reachability, perception, approach execution and environment collision.
"""
import argparse
import json
import os
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import trimesh

from manipulation_tools.preprocessing.gloria import JOINT_MAP, transform
from manipulation_tools.server.config import load_paths
from manipulation_tools.backends.grasp_depth import GraspDepthCalibrator
from manipulation_tools.backends.native import NativeBackend, matrix
from manipulation_tools.contracts import Grasps, Grasp

MODELS = {}


def objects():
    return {
        "box": [("box", [.0175, .01, .0125], [0, 0, 0])],
        "bottle": [("cylinder", [.025, .06], [0, 0, -.02]),
                   ("cylinder", [.012, .02], [0, 0, .06])],
        "drawer_handle": [("cylinder", [.009, .06], [0, 0, 0])],
        "thin_handle": [("cylinder", [.004, .06], [0, 0, 0])],
        "wide_box": [("box", [.04, .025, .025], [0, 0, 0])],
    }


def surface(parts):
    meshes = []
    for kind, size, pos in parts:
        mesh = (trimesh.creation.box(extents=2 * np.array(size)) if kind == "box"
                else trimesh.creation.cylinder(radius=size[0], height=2 * size[1]))
        mesh.apply_translation(pos)
        meshes.append(mesh)
    return trimesh.util.concatenate(meshes)


def attributes(T):
    x, y, z, w = Rotation.from_matrix(T[:3, :3]).as_quat()
    return {"pos": " ".join(map(str, T[:3, 3])), "quat": " ".join(map(str, [w, x, y, z]))}


def replay(bundle, parts, grasp, *, offset=0., mass=.03, friction=.8, render_path=None):
    os.environ.setdefault("MUJOCO_GL", "egl")
    import mujoco
    manifest = json.loads((bundle / "manifest.json").read_text())
    registration = json.loads((bundle / "registration.json").read_text())
    root = ET.Element("mujoco", model="learned_grasp_retention")
    ET.SubElement(root, "compiler", angle="radian")
    ET.SubElement(root, "option", timestep=".001", gravity="0 0 -9.81", iterations="100", integrator="implicitfast")
    default = ET.SubElement(root, "default")
    ET.SubElement(default, "geom", friction=f"{friction} .005 .0001", solref=".005 1", condim="4")
    asset = ET.SubElement(root, "asset")
    for name, link in manifest["links"].items():
        if "mesh" in link:
            ET.SubElement(asset, "mesh", name=name, file=str((bundle / link["mesh"]).resolve()))
    world = ET.SubElement(root, "worldbody")
    ET.SubElement(world, "light", pos="0 -1 2", dir="0 0 -1")
    origin = np.eye(4)
    origin[2, 3] = .4
    obj = ET.SubElement(world, "body", name="object", **attributes(origin))
    ET.SubElement(obj, "freejoint", name="object_free")
    for i, (kind, size, pos) in enumerate(parts):
        ET.SubElement(obj, "geom", name=f"object_{i}", type=kind, size=" ".join(map(str, size)),
                      pos=" ".join(map(str, pos)), mass=str(mass / len(parts)), rgba=".2 .65 .3 1")
    ET.SubElement(world, "body", name="support", mocap="true", **attributes(origin))
    G = origin @ grasp.copy()
    G[:3, 3] += G[:3, 2] * offset
    A = G @ np.array(registration["frames"]["T_grasp_adapter"])
    ET.SubElement(world, "body", name="target", mocap="true", **attributes(A))
    bodies = {"adapter": ET.SubElement(world, "body", name="adapter", **attributes(A))}
    ET.SubElement(bodies["adapter"], "freejoint", name="fixture_free")
    equality = ET.SubElement(root, "equality")
    ET.SubElement(equality, "weld", name="support_weld", body1="support", body2="object", solref=".002 1")
    ET.SubElement(equality, "weld", body1="target", body2="adapter", solref=".002 1")
    for joint in manifest["joints"]:
        bodies[joint["child"]] = ET.SubElement(bodies[joint["parent"]], "body", name=joint["child"],
                                              **attributes(transform(joint["origin"])))
        if joint["type"] == "prismatic":
            ET.SubElement(bodies[joint["child"]], "joint", name=joint["id"], type="slide",
                          axis=" ".join(map(str, joint["axis"])), range=" ".join(map(str, joint["limits_m"])),
                          damping=str(manifest["controller"]["damping"]))
    for name, link in manifest["links"].items():
        ixx, ixy, ixz, iyy, iyz, izz = link["inertia_kg_m2"]
        ET.SubElement(bodies[name], "inertial", mass=str(link["mass_kg"]),
                      pos=" ".join(map(str, link["center_of_mass_m"])),
                      fullinertia=" ".join(map(str, [ixx, iyy, izz, ixy, ixz, iyz])))
        if "mesh" in link:
            ET.SubElement(bodies[name], "geom", name=name + "_geom", type="mesh", mesh=name, rgba=".15 .15 .18 1")
    contact = ET.SubElement(root, "contact")
    for a, b in manifest["collision_exclusions"]:
        ET.SubElement(contact, "exclude", body1=a, body2=b)
    actuator = ET.SubElement(root, "actuator")
    for name in JOINT_MAP.values():
        force = manifest["controller"]["max_force_n"]
        ET.SubElement(actuator, "position", joint=name, name=name, kp=str(manifest["controller"]["kp_n_per_m"]),
                      kv=str(manifest["controller"]["kd_n_s_per_m"]), forcerange=f"{-force} {force}")
    key = (str(bundle), json.dumps(parts), mass, friction)
    if key not in MODELS:
        MODELS[key] = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    model = MODELS[key]
    data = mujoco.MjData(model)
    address = model.joint("fixture_free").qposadr[0]
    data.qpos[address:address + 3] = A[:3, 3]
    x, y, z, w = Rotation.from_matrix(A[:3, :3]).as_quat()
    data.qpos[address + 3:address + 7] = [w, x, y, z]
    target_id = model.body("target").mocapid[0]
    data.mocap_pos[target_id] = A[:3, 3]
    data.mocap_quat[target_id] = [w, x, y, z]
    mujoco.mj_forward(model, data)
    forbidden = set()
    initial_penetration = 0.
    bilateral = 0
    held = 0
    release_relative = None
    slip = 0.
    renderer = mujoco.Renderer(model, height=480, width=640) if render_path else None
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0, 0, .45]
    camera.distance = .55
    camera.azimuth = 135
    camera.elevation = -15
    frames = []
    for step in range(4000):
        t = step * .001
        for name in JOINT_MAP.values():
            data.ctrl[model.actuator(name).id] = min(t / 1., 1.) * manifest["grip"]["closed"][name]
        if step == 1500:
            data.eq_active[model.equality("support_weld").id] = 0
            release_relative = data.xpos[model.body("object").id] - data.xpos[model.body("adapter").id]
        lift = .12 * np.clip((t - 1.5) / 1.5, 0., 1.)
        data.mocap_pos[model.body("target").mocapid[0], 2] = A[2, 3] + lift
        mujoco.mj_step(model, data)
        fingers = set()
        for c in data.contact:
            names = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g) for g in (c.geom1, c.geom2)]
            if any(n.startswith("object_") for n in names):
                fingers.update(n for n in names if n in {"link1_geom", "link2_geom"})
                forbidden.update(n for n in names if n in {"adapter_geom", "base_link_geom"})
                if step == 0:
                    initial_penetration = max(initial_penetration, -float(c.dist))
        if t > 3.5:
            held += 1
            bilateral += int(len(fingers) == 2)
            relative = data.xpos[model.body("object").id] - data.xpos[model.body("adapter").id]
            slip = max(slip, float(np.linalg.norm(relative - release_relative)))
        if renderer and step % 80 == 0:
            renderer.update_scene(data, camera)
            frames.append(renderer.render().copy())
    result = {"offset_m": float(offset), "mass_kg": mass, "friction": friction,
              "slip_m": slip, "bilateral_hold_fraction": bilateral / held,
              "initial_penetration_m": initial_penetration, "forbidden_contacts": sorted(forbidden),
              "passed": bool(slip < .01 and bilateral == held and not forbidden and initial_penetration < .001)}
    if renderer:
        from PIL import Image
        images = [Image.fromarray(f) for f in frames]
        images[0].save(render_path, save_all=True, append_images=images[1:], duration=80, loop=0)
        renderer.close()
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--reuse", action="store_true", help="Replay previously saved predictions")
    parser.add_argument("--top-k", type=int, default=8)
    parser.add_argument("--seeds", type=int, nargs="+", default=[42, 43, 44])
    parser.add_argument("--offset-sweep", action="store_true")
    parser.add_argument("--mass", type=float, default=.03)
    parser.add_argument("--friction", type=float, default=.8)
    parser.add_argument("--render", action="store_true")
    parser.add_argument("--reuse-physics", action="store_true", help="Reuse identical saved physics trials")
    parser.add_argument("--service-check", action="store_true", help="Replay highest-ranked native service results")
    parser.add_argument("--objects", nargs="+", choices=list(objects()), default=list(objects()))
    args = parser.parse_args()
    if args.service_check and (args.reuse or args.offset_sweep):
        parser.error("--service-check requires inference and cannot be combined with --reuse or --offset-sweep")
    paths = load_paths(args.config)
    bundle = paths.data_dir / "grippers/generated/gloria_m"
    args.output.mkdir(parents=True, exist_ok=True)
    filename = ("selected_comparison.json" if args.service_check else
                "offset_sweep.json" if args.offset_sweep else "comparison.json")
    previous_file = args.output / filename
    previous = {}
    if args.reuse_physics and previous_file.exists():
        previous = {(r["object"], r["seed"], r["rank"], r["mode"]): r
                    for r in json.loads(previous_file.read_text())}
    gripper_config = json.loads((bundle / "config.json").read_text())
    sweep = gripper_config["sweep_volume"]
    calibration = GraspDepthCalibrator.gloria(SimpleNamespace(
        sweep_volume=np.array(sweep["extents"] + sweep["offset"]),
        collision_mesh=trimesh.load(bundle / "coll_mesh.obj", force="mesh")), bundle)
    if not args.reuse:
        os.environ["GRASPGENX_CHECKPOINT_DIR"] = str(paths.data_dir / "checkpoints/graspgenx")
        os.environ["GRASPGENX_GRIPPER_CFG_DIR"] = str(paths.data_dir / "grippers/gripper_descriptions")
        import torch
        from graspgenx.grasp_server import GraspGenXSampler, load_grasp_gen_model
        from graspgenx.utils.checkpoint_io import load_model_cfg
        cfg = load_model_cfg(str(paths.data_dir / "checkpoints/graspgenx/release/gen"),
                             str(paths.data_dir / "checkpoints/graspgenx/release/dis"))
        if cfg.diffusion.gripper_backbone != "sweep_volume_v2" or cfg.discriminator.gripper_backbone != "sweep_volume_v2":
            raise ValueError("Benchmark requires validated sweep_volume_v2 checkpoints")
        sampler = GraspGenXSampler(cfg, gripper_name="gloria_m", model=load_grasp_gen_model(cfg))
        if args.service_check:
            backend = NativeBackend(paths, SimpleNamespace(sampler_cache=2), None)
            backend.cfg, backend.model = cfg, sampler.model
    metadata = {
        "bundle_fingerprint": json.loads((bundle / "registration.json").read_text())["fingerprint"],
        "cuda_visible_devices": os.environ.get("CUDA_VISIBLE_DEVICES"),
        "mass_kg": args.mass, "friction": args.friction, "seeds": args.seeds,
        "objects": args.objects, "proposals": 64, "top_k": args.top_k,
        "scope": "Full synthetic surfaces; supported closure, free-object lift and hold; no Gymnasium, arm, approach or drawer mechanics",
    }
    (args.output / "metadata.json").write_text(json.dumps(metadata, indent=4) + "\n")
    rows = []
    for name, parts in objects().items():
        if name not in args.objects:
            continue
        for seed in args.seeds:
            saved = args.output / f"{name}_{seed}.npz"
            if not args.reuse and not saved.exists():
                points, _ = trimesh.sample.sample_surface(surface(parts), 2048, seed=seed)
                points = np.asarray(points, dtype=np.float32)
                torch.manual_seed(seed)
                np.random.seed(seed)
                g, s = sampler.run_inference(points, sampler, num_grasps=64, topk_num_grasps=args.top_k,
                                            min_grasps=1, max_tries=1, remove_outliers=False)
                np.savez(saved, points=points, grasps=g.cpu().numpy(), scores=s.cpu().numpy())
            predictions = np.load(saved)
            if args.service_check:
                torch.manual_seed(seed)
                np.random.seed(seed)
                response = backend.grasps(Grasps(gripper_id="gloria_m", points=predictions["points"].tolist(),
                                                num_grasps=64, top_k=args.top_k))
                for item in response["grasps"]:
                    Grasp.model_validate(item)
                before_render = args.output / f"{name}_{seed}_raw_selected.gif" if args.render else None
                after_render = args.output / f"{name}_{seed}_calibrated_selected.gif" if args.render else None
                raw = replay(bundle, parts, predictions["grasps"][0], mass=args.mass,
                             friction=args.friction, render_path=before_render)
                selected = response["grasps"][0] if response["grasps"] else None
                calibrated = (replay(bundle, parts, matrix(selected["pose"]), mass=args.mass,
                                     friction=args.friction, render_path=after_render) if selected else None)
                rows.append({"fixture": f"{name}_{seed}", "raw_top1": raw,
                             "calibrated_top1": calibrated, "service": response})
                print(name, seed, raw["passed"], calibrated["passed"] if calibrated else "rejected", flush=True)
                (args.output / filename).write_text(json.dumps(rows, indent=4) + "\n")
                continue
            refined = calibration.refine(predictions["points"], predictions["grasps"][:args.top_k])
            for i, grasp in enumerate(predictions["grasps"][:args.top_k]):
                offsets = [("raw", 0.), ("calibrated", refined[i][1])]
                if args.offset_sweep:
                    offsets = [("sweep", offset) for offset in (0., .005, .010, .015, .020)]
                for mode, offset in offsets:
                    render = (args.output / f"{name}_{seed}_{mode}.gif"
                              if args.render and i == 0 and seed == args.seeds[0] else None)
                    prior = previous.get((name, seed, i, mode))
                    if (prior and render is None and abs(prior["offset_m"] - offset) < 1e-9
                            and prior["mass_kg"] == args.mass and prior["friction"] == args.friction):
                        result = prior
                    else:
                        result = replay(bundle, parts, grasp, offset=offset, mass=args.mass,
                                        friction=args.friction, render_path=render)
                    rows.append({**result, "object": name, "seed": seed, "rank": i,
                                 "mode": mode, "depth_status": refined[i][2],
                                 "confidence": float(predictions["scores"][i])})
            group = [r for r in rows if r["object"] == name and r["seed"] == seed]
            print(name, seed, {mode: sum(r["passed"] for r in group if r["mode"] == mode)
                              for mode in {r["mode"] for r in group}}, flush=True)
            (args.output / filename).write_text(json.dumps(rows, indent=4) + "\n")


if __name__ == "__main__":
    main()
