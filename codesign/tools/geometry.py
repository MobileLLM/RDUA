"""MuJoCo collision geometry in world coordinates."""
import numpy as np
import trimesh

def geom_mesh(model, data, index):
    import mujoco
    kind, size = model.geom_type[index], model.geom_size[index]
    if kind == mujoco.mjtGeom.mjGEOM_BOX:
        mesh = trimesh.creation.box(extents=2*size)
    elif kind == mujoco.mjtGeom.mjGEOM_SPHERE:
        mesh = trimesh.creation.icosphere(subdivisions=2, radius=size[0])
    elif kind == mujoco.mjtGeom.mjGEOM_CYLINDER:
        mesh = trimesh.creation.cylinder(radius=size[0], height=2*size[1], sections=32)
    elif kind == mujoco.mjtGeom.mjGEOM_CAPSULE:
        mesh = trimesh.creation.capsule(radius=size[0], height=2*size[1])
    elif kind == mujoco.mjtGeom.mjGEOM_MESH:
        mid = model.geom_dataid[index]
        v, nv = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
        f, nf = model.mesh_faceadr[mid], model.mesh_facenum[mid]
        mesh = trimesh.Trimesh(vertices=model.mesh_vert[v:v+nv], faces=model.mesh_face[f:f+nf], process=False)
    else:
        raise ValueError(f'unsupported scene geometry: {kind}')
    transform = np.eye(4)
    transform[:3, :3] = data.geom_xmat[index].reshape(3, 3)
    transform[:3, 3] = data.geom_xpos[index]
    mesh.apply_transform(transform)
    return mesh

