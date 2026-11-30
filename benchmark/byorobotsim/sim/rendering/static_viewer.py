"""Static visualization helpers for voxel and resolved robot geometry."""

from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING, Any

from ..core.spatial import compose_transform
from ..core.robot import create_trimesh_mesh
from ..core.voxel import ArmModule, ToolModule, JointModule

if TYPE_CHECKING:
    from ..core import CompositeRobot, JointPose, VoxelRobot


def show_voxel(
    robot: VoxelRobot,
    output_path: str | Path | None = None,
    *,
    show: bool = True,
) -> None:
    """Open or save a centimetre-grid view showing individual arm cubes."""

    def module_boxes(
        module: ArmModule | JointModule | ToolModule,
    ) -> tuple[tuple[tuple[float, float, float], tuple[float, float, float], str], ...]:
        """Return local centers, dimensions, and colors for one module."""
        if isinstance(module, ArmModule):
            return tuple(
                (tuple(-0.5 * module.size[axis] + (index + 0.5) * module.cube_size
                       for axis, index in enumerate((ix, iy, iz))),
                 (module.cube_size,) * 3, "#ebedf0")
                for ix in range(round(module.size[0] / module.cube_size))
                for iy in range(round(module.size[1] / module.cube_size))
                for iz in range(round(module.size[2] / module.cube_size))
            )
        if isinstance(module, ToolModule):
            return (((0.0, 0.0, 0.0), (10.0, 10.0, 10.0), "#f26b21"),)
        return (((0.0, 0.0, 0.0), module.size, "#707882"),)

    def module_origins() -> dict[str, tuple[float, float, float]]:
        """Resolve zero-configuration module origins from the rooted tree."""
        root = robot.modules[robot.root_module]
        root_bounds = tuple(
            min(center[axis] - 0.5 * size[axis] for center, size, _ in module_boxes(root))
            for axis in range(3)
        )
        root_origin = tuple(-value for value in root_bounds)
        origins = {robot.root_module: root_origin}
        pending = list(robot.connections)
        while pending:
            progress = False
            for connection in tuple(pending):
                parent_origin = origins.get(connection.parent)
                if parent_origin is None:
                    continue
                parent_face = robot.module_faces(connection.parent)[connection.parent_face]
                child_face = robot.module_faces(connection.child)[connection.child_face]
                origins[connection.child] = tuple(
                    parent_origin[index] + parent_face.local_pos[index] - child_face.local_pos[index]
                    for index in range(3)
                )
                pending.remove(connection)
                progress = True
            if not progress:
                raise ValueError("Voxel robot connections cannot be placed from the root")
        return origins

    def voxel_boxes() -> tuple[tuple[float, float, float, float, float, float, str], ...]:
        """Return arm cubes and joint housings in root-aligned coordinates."""
        origins = module_origins()
        boxes: list[tuple[float, float, float, float, float, float, str]] = []
        for module_id, module in robot.modules.items():
            origin = origins[module_id]
            for center, size, color in module_boxes(module):
                world_center = tuple(origin[index] + center[index] for index in range(3))
                corner = tuple(world_center[index] - 0.5 * size[index] for index in range(3))
                boxes.append((*corner, *size, color))
        return tuple(boxes)

    def grid_bounds(
        boxes: tuple[tuple[float, float, float, float, float, float, str], ...],
    ) -> tuple[tuple[int, int, int], tuple[int, int, int]]:
        """Return whole-centimetre limits containing every fractional cuboid."""
        import math

        lower = tuple(
            math.floor(min(0.0, min(box[index] for box in boxes)))
            for index in range(3)
        )
        upper = tuple(
            math.ceil(max(1.0, max(box[index] + box[index + 3] for box in boxes)))
            for index in range(3)
        )
        return lower, upper

    def draw_grid(axes: Any, lower: tuple[int, int, int], upper: tuple[int, int, int]) -> None:
        """Draw a floor and two wall grids as a spatial voxel reference."""
        x0, y0, z0 = lower
        x1, y1, z1 = upper
        grid_style = {"color": "#8b98a5", "linewidth": 0.55, "alpha": 0.6}
        for x in range(x0, x1 + 1):
            axes.plot((x, x), (y0, y1), (z0, z0), **grid_style)
            axes.plot((x, x), (y0, y0), (z0, z1), **grid_style)
        for y in range(y0, y1 + 1):
            axes.plot((x0, x1), (y, y), (z0, z0), **grid_style)
            axes.plot((x0, x0), (y, y), (z0, z1), **grid_style)
        for z in range(z0, z1 + 1):
            axes.plot((x0, x1), (y0, y0), (z, z), **grid_style)
            axes.plot((x0, x0), (y0, y1), (z, z), **grid_style)

    def configure_axes(axes: Any, lower: tuple[int, int, int], upper: tuple[int, int, int]) -> None:
        """Set equal-scale axes with adaptive centimetre tick spacing."""
        x0, y0, z0 = lower
        x1, y1, z1 = upper
        axes.set_xlim(x0, x1)
        axes.set_ylim(y0, y1)
        axes.set_zlim(z0, z1)
        span = max(x1 - x0, y1 - y0, z1 - z0)
        step = max(1, int((span + 11) // 12))
        axes.set_xticks(range(x0, x1 + 1, step))
        axes.set_yticks(range(y0, y1 + 1, step))
        axes.set_zticks(range(z0, z1 + 1, step))
        axes.set_xlabel("X (cm)", labelpad=12)
        axes.set_ylabel("Y (cm)", labelpad=12)
        axes.set_zlabel("Z (cm)", labelpad=12)
        axes.set_box_aspect((max(1, x1 - x0), max(1, y1 - y0), max(1, z1 - z0)))

    try:
        from matplotlib import pyplot as plt
        from matplotlib.patches import Patch
    except ImportError as exc:
        raise RuntimeError("Voxel visualization requires matplotlib") from exc

    boxes = voxel_boxes()
    figure = plt.figure(figsize=(10, 8))
    axes = figure.add_subplot(projection="3d")
    for x, y, z, dx, dy, dz, color in boxes:
        axes.bar3d(x, y, z, dx, dy, dz, color=color, edgecolor="#343a40", linewidth=0.7, shade=True)

    origins = module_origins()
    for module_id, module in robot.modules.items():
        if not isinstance(module, JointModule):
            continue
        face = module.mount_faces()[module.rotation_face]
        center = tuple(origins[module_id][axis] + face.local_pos[axis] for axis in range(3))
        direction = module.axis
        marker_offset = tuple(0.04 * value for value in direction)
        marker = tuple(center[axis] + marker_offset[axis] for axis in range(3))
        axes.scatter(*marker, color="#27c2ff", edgecolor="#08384b", s=75, depthshade=False)
        axes.quiver(*center, *direction, length=max(1.0, min(module.size) * 0.25), color="#27c2ff", linewidth=2.0)

    lower, upper = grid_bounds(boxes)
    draw_grid(axes, lower, upper)
    configure_axes(axes, lower, upper)
    grid_cm = robot.grid_unit_m * 100.0
    axes.set_title(f"Voxel robot: {robot.robot_id}\ngrid unit: {grid_cm:g} cm; arms built from cubes", pad=18)
    legend_handles = [
        Patch(facecolor="#ebedf0", edgecolor="#343a40", label="Arm module"),
        Patch(facecolor="#707882", edgecolor="#343a40", label="Joint housing"),
        Patch(facecolor="#27c2ff", edgecolor="#08384b", label="Rotating face"),
    ]
    if any(isinstance(module, ToolModule) for module in robot.modules.values()):
        legend_handles.append(Patch(facecolor="#f26b21", edgecolor="#343a40", label="Tool placeholder"))
    axes.legend(handles=legend_handles, loc="upper left")
    axes.view_init(elev=26, azim=-56)
    figure.subplots_adjust(left=0.04, right=0.91, bottom=0.10, top=0.84)
    if output_path is not None:
        figure.savefig(Path(output_path), dpi=200)
    if show:
        plt.show()
    else:
        plt.close(figure)


def show_robot(robot: CompositeRobot, pose: JointPose) -> None:
    """Display visual geometry at a kinematic pose without using a simulator."""
    try:
        import pyglet  # noqa: F401
        import trimesh
    except ImportError as exc:
        raise RuntimeError(
            "Static visualization requires trimesh and pyglet"
        ) from exc

    transforms = robot.forward_kinematics(pose)
    scene = trimesh.Scene()
    for link in robot.links:
        for geometry in link.visuals:
            mesh = create_trimesh_mesh(geometry, robot.meshes, trimesh)
            position, quaternion = compose_transform(
                *transforms[link.id], *geometry.transform,
            )
            transform = trimesh.transformations.quaternion_matrix(quaternion)
            transform[:3, 3] = position
            mesh.apply_transform(transform)
            mesh.visual.face_colors = tuple(round(max(0.0, min(1.0, value)) * 255.0) for value in geometry.rgba)
            scene.add_geometry(mesh, geom_name=geometry.id)
    try:
        scene.show()
    except Exception as exc:
        raise RuntimeError(
            "Unable to open the static 3D viewer; verify that a graphical "
            "display and OpenGL are available."
        ) from exc
