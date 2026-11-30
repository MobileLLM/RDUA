"""Translate OBJ sidecar materials into explicit MuJoCo visual assets."""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET

from PIL import Image


def add_obj_materials(root: ET.Element, directory: Path) -> None:
    """Restore OBJ colors, opacity, and UV textures, splitting multi-material visuals."""
    assets = root.find("asset")
    if assets is None:
        return
    meshes = {mesh.get("name"): mesh for mesh in assets.findall("mesh")}
    converted: dict[str, list[tuple[str, str]]] = {}
    textures: dict[Path, str] = {}
    for body in root.findall(".//body"):
        for geom in list(body.findall("geom")):
            mesh_name = geom.get("mesh")
            if geom.get("group") != "1" or geom.get("material") or mesh_name not in meshes:
                continue
            mesh = meshes[mesh_name]
            path = directory / mesh.get("file", "")
            if path.suffix.lower() != ".obj":
                continue
            if mesh_name not in converted:
                vertices: list[str] = []
                uvs: list[str] = []
                normals: list[str] = []
                faces: dict[str, list[list[tuple[int, ...]]]] = {}
                materials: dict[str, dict[str, str]] = {}
                material_name = ""
                libraries = []
                for line in path.read_text().splitlines():
                    fields = line.partition("#")[0].split()
                    if not fields:
                        continue
                    kind, *values = fields
                    if kind == "mtllib":
                        libraries.extend(path.parent / value for value in values)
                    elif kind in {"v", "vt", "vn"}:
                        {"v": vertices, "vt": uvs, "vn": normals}[kind].append(" ".join(fields))
                    elif kind == "usemtl":
                        material_name = " ".join(values)
                    elif kind == "f":
                        # Resolve relative indices at the face, before compacting each part.
                        corners = []
                        for value in values:
                            indices = []
                            for index, count in zip(value.split("/"), (len(vertices), len(uvs), len(normals))):
                                number = int(index) if index else 0
                                indices.append(number if number >= 0 else count + number + 1)
                            corners.append(tuple(indices))
                        faces.setdefault(material_name, []).append(corners)
                for library in libraries:
                    current = None
                    for line in library.read_text().splitlines():
                        fields = line.partition("#")[0].split(maxsplit=1)
                        if len(fields) != 2:
                            continue
                        key, value = fields
                        if key == "newmtl":
                            current = materials.setdefault(value, {})
                        elif current is not None:
                            current[key] = value
                            if key == "map_Kd":
                                current[key] = str((library.parent / value).resolve())
                parts = []
                for index, (name, polygons) in enumerate(faces.items()):
                    if name not in materials:
                        raise ValueError(f"Missing OBJ material {name!r} in {path}")
                    source = materials[name]
                    finish = f"{mesh_name}_finish_{index}"
                    alpha = source.get("d", str(1 - float(source.get("Tr", "0"))))
                    attributes = {"name": finish, "rgba": source.get("Kd", "1 1 1") + " " + alpha}
                    if "Ks" in source:
                        attributes["specular"] = str(sum(map(float, source["Ks"].split())) / 3)
                    if "Ns" in source:
                        attributes["shininess"] = str(min(1.0, max(0.0, float(source["Ns"]) / 1000)))
                    if "map_Kd" in source:
                        texture_path = Path(source["map_Kd"])
                        if texture_path not in textures:
                            texture_name = f"obj_texture_{len(textures)}"
                            textures[texture_path] = texture_name
                            # MuJoCo file textures require PNG; preserve source sidecars for URDF.
                            image_path = texture_path
                            if texture_path.suffix.lower() != ".png":
                                image_path = texture_path.with_suffix(".mujoco.png")
                                with Image.open(texture_path) as image:
                                    image.convert("RGB").save(image_path)
                            ET.SubElement(assets, "texture", name=texture_name, type="2d",
                                          file=image_path.relative_to(directory.resolve()).as_posix())
                        attributes.update(texture=textures[texture_path], texuniform="false")
                    ET.SubElement(assets, "material", **attributes)
                    part_name = mesh_name
                    if len(faces) > 1:
                        part_name = f"{mesh_name}_material_{index}"
                        # Compact vertices and UVs together; unused vertices distort mesh bounds.
                        remaps: list[dict[int, int]] = [{}, {}, {}]
                        for polygon in polygons:
                            for corner in polygon:
                                for mapping, number in zip(remaps, corner):
                                    if number:
                                        mapping.setdefault(number, len(mapping) + 1)
                        lines = [records[number - 1] for records, mapping in zip(
                            (vertices, uvs, normals), remaps) for number in mapping]
                        if len(remaps[0]) == 3:
                            # MuJoCo requires four vertices, even for a single visual triangle.
                            # An unused interior point preserves both faces and mesh bounds.
                            points = [list(map(float, vertices[number - 1].split()[1:4]))
                                      for number in remaps[0]]
                            lines.append("v " + " ".join(str(sum(axis) / 3) for axis in zip(*points)))
                        for polygon in polygons:
                            values = ["/".join(str(mapping[number]) if number else ""
                                              for mapping, number in zip(remaps, corner)) for corner in polygon]
                            lines.append("f " + " ".join(values))
                        part_path = path.with_name(f"{path.stem}_material_{index}.obj")
                        part_path.write_text("\n".join(lines) + "\n")
                        part_mesh = deepcopy(mesh)
                        part_mesh.set("name", part_name)
                        part_mesh.set("file", part_path.relative_to(directory).as_posix())
                        assets.append(part_mesh)
                    parts.append((part_name, finish))
                converted[mesh_name] = parts
            parts = converted[mesh_name]
            if not parts:
                continue
            position = list(body).index(geom)
            body.remove(geom)
            for index, (part_name, finish) in enumerate(parts):
                visual = deepcopy(geom)
                visual.set("mesh", part_name)
                visual.set("material", finish)
                if len(parts) > 1 and geom.get("name"):
                    visual.set("name", f"{geom.get('name')}_material_{index}")
                body.insert(position + index, visual)
