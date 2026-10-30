"""Drag a Viser tool target to explore a modular robot's inverse kinematics.

Run: uv run python codesign/examples/ik_viewer.py --robot codesign/examples/6_dof/robot.yaml
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import threading
import time

# Support direct execution as well as python -m codesign.examples.ik_viewer.
if __package__ in (None, ''):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

import mujoco
import numpy as np
import trimesh
import viser

from byorobotsim.sim import CompositeRobot, RobotGymnasium, RobotSpec, SimulationConfig
from byorobotsim.sim.core.robot import JointPose


class ToolIK:
    """Warm-started, joint-limited damped least-squares IK for one gripper chain."""

    def __init__(self, robot, model, data, end_effector):
        self.model, self.data = model, data
        if end_effector not in robot.gripper_controls:
            raise ValueError(f'Choose an end effector from {list(robot.gripper_controls)}')
        module = robot.voxel.modules[end_effector]
        if module.profile != 'piper_hand':
            raise ValueError('This example currently defines the TCP for piper_hand only')
        # Match codesign reachability: grasp center is 13 cm along the asset's +Z.
        self.body = model.body(robot.module_links[(end_effector, 'world')]).id
        ancestors, node = set(), self.body
        while node:
            ancestors.add(node)
            node = int(model.body_parentid[node])
        finger_joints = {j for control in robot.gripper_controls.values() for j in control.open_targets}
        joints = [model.joint(j.id).id for j in robot.joints
                  if j.type in ('revolute', 'prismatic') and j.control.motorized
                  and j.id not in finger_joints
                  and model.jnt_bodyid[model.joint(j.id).id] in ancestors]
        if not joints:
            raise ValueError('The selected end effector has no actuated ancestor joints')
        self.addresses = model.jnt_qposadr[joints]
        self.dofs = model.jnt_dofadr[joints]
        self.limits = np.array([model.jnt_range[j] if model.jnt_limited[j]
                               else [-np.inf, np.inf] for j in joints])
        self.jp = np.zeros((3, model.nv))
        self.jr = np.zeros((3, model.nv))
        mujoco.mj_forward(model, data)

    def pose(self):
        """Return the grasp-center pose in world coordinates, quaternion in wxyz."""
        rotation = self.data.xmat[self.body].reshape(3, 3)
        return (self.data.xpos[self.body] + rotation @ np.array([0., 0., .13]),
                self.data.xquat[self.body].copy())

    def error(self, target_position, target_quaternion):
        """Compute position and shortest world-frame angular errors."""
        position, quaternion = self.pose()
        delta = np.empty(4)
        mujoco.mju_mulQuat(delta, target_quaternion, quaternion * [1, -1, -1, -1])
        if delta[0] < 0:
            delta *= -1
        angular = np.empty(3)
        mujoco.mju_quat2Vel(angular, delta, 1.)
        return target_position - position, angular

    def step(self, target_position, target_quaternion, orientation=True):
        """Take bounded descent steps, retaining the current pose if error worsens."""
        weight = .2 if orientation else 0.
        for _ in range(6):
            pe, re = self.error(target_position, target_quaternion)
            if np.linalg.norm(pe) < .001 and (not orientation or np.linalg.norm(re) < .01):
                break
            error = np.r_[pe, weight * re]
            mujoco.mj_jac(self.model, self.data, self.jp, self.jr, self.pose()[0], self.body)
            jac = np.vstack((self.jp[:, self.dofs], weight * self.jr[:, self.dofs]))
            delta = jac.T @ np.linalg.solve(jac @ jac.T + 1e-4 * np.eye(6), error)
            delta *= min(1., .01 / max(np.max(np.abs(delta)), 1e-12))
            previous = self.data.qpos[self.addresses].copy()
            for scale in (1., .5, .25, .125):
                self.data.qpos[self.addresses] = np.clip(previous + scale * delta,
                                                       self.limits[:, 0], self.limits[:, 1])
                mujoco.mj_forward(self.model, self.data)
                new_pe, new_re = self.error(target_position, target_quaternion)
                if np.linalg.norm(np.r_[new_pe, weight * new_re]) < np.linalg.norm(error):
                    break
            else:
                self.data.qpos[self.addresses] = previous
                mujoco.mj_forward(self.model, self.data)
                break


def add_geometry(server, model):
    """Upload visual geometry once; subsequent frames update only its transforms."""
    nodes = {}
    for i in range(model.ngeom):
        if model.geom_group[i] >= 3 or model.geom_rgba[i, 3] <= 0:
            continue
        kind, size = model.geom_type[i], model.geom_size[i]
        if kind == mujoco.mjtGeom.mjGEOM_MESH:
            mid = model.geom_dataid[i]
            va, vn = model.mesh_vertadr[mid], model.mesh_vertnum[mid]
            fa, fn = model.mesh_faceadr[mid], model.mesh_facenum[mid]
            mesh = trimesh.Trimesh(model.mesh_vert[va:va+vn], model.mesh_face[fa:fa+fn], process=False)
        elif kind == mujoco.mjtGeom.mjGEOM_BOX:
            mesh = trimesh.creation.box(extents=2 * size)
        elif kind in (mujoco.mjtGeom.mjGEOM_SPHERE, mujoco.mjtGeom.mjGEOM_ELLIPSOID):
            mesh = trimesh.creation.icosphere(subdivisions=2)
            mesh.vertices *= size[0] if kind == mujoco.mjtGeom.mjGEOM_SPHERE else size
        elif kind == mujoco.mjtGeom.mjGEOM_CYLINDER:
            mesh = trimesh.creation.cylinder(radius=size[0], height=2 * size[1])
        elif kind == mujoco.mjtGeom.mjGEOM_CAPSULE:
            mesh = trimesh.creation.capsule(radius=size[0], height=2 * size[1])
        elif kind == mujoco.mjtGeom.mjGEOM_PLANE:
            continue  # The viewer supplies its own ground grid.
        else:
            raise ValueError(f'Unsupported visual geometry type: {kind}')
        nodes[i] = server.scene.add_mesh_simple(
            f'/robot/geom_{i}', vertices=mesh.vertices, faces=mesh.faces,
            color=tuple((model.geom_rgba[i, :3] * 255).astype(int)),
            opacity=float(model.geom_rgba[i, 3]))
    return nodes


def run(args):
    """Start the server and follow the shared target at 30 Hz until interrupted."""
    spec = RobotSpec.from_yaml(args.robot)
    robot = CompositeRobot.from_spec(spec)
    end_effector = args.end_effector
    if end_effector is None:
        if len(robot.gripper_controls) != 1:
            raise ValueError('Specify --end-effector for a robot with multiple grippers')
        end_effector = next(iter(robot.gripper_controls))
    initial = dict(robot.joint_pose_zero().positions_rad) | dict(spec.initial_pose_rad)
    for control in robot.gripper_controls.values():
        initial.update(control.open_targets)
    with RobotGymnasium(robot, engine='mujoco', initial_pose=JointPose(initial),
                        sim_config=SimulationConfig(headless=True)) as env:
        env.reset()
        model, data = env.runtime.model, env.runtime.data
        ik = ToolIK(robot, model, data, end_effector)
        home = data.qpos.copy()
        orientation = args.mode == 'pose' or (args.mode == 'auto' and len(ik.dofs) >= 6)
        server = viser.ViserServer(host=args.host, port=args.port, label='Robot IK viewer')
        try:
            server.scene.set_up_direction('+z')
            server.scene.add_grid('/ground', width=3, height=3, cell_size=.1)
            nodes = add_geometry(server, model)
            position, quaternion = ik.pose()
            server.initial_camera.look_at = tuple(position * .5)
            server.initial_camera.position = tuple(position * .5 + [1.4, -1.4, 1.])
            target = server.scene.add_transform_controls('/target', position=position, wxyz=quaternion,
                                                        scale=.18, disable_rotations=not orientation)
            actual = server.scene.add_frame('/actual_tcp', position=position, wxyz=quaternion,
                                            axes_length=.08, axes_radius=.002)
            mode = server.gui.add_checkbox('Track orientation', initial_value=orientation)
            reset = server.gui.add_button('Reset home')
            status = server.gui.add_markdown('Starting IK…')
            server.gui.add_markdown('Drag the target axes or planes to move; use rings to rotate. '
                                    'The small frame shows the actual grasp center.\n\n'
                                    'Kinematic preview: joint limits enforced; collisions and dynamics are not enforced.')
            pending_reset = threading.Event()

            @reset.on_click
            def reset_home(_):
                pending_reset.set()

            print(f'Open http://{args.host}:{server.get_port()} — {args.robot}', flush=True)
            while True:
                started = time.monotonic()
                if pending_reset.is_set():
                    pending_reset.clear()
                    data.qpos[:] = home
                    mujoco.mj_forward(model, data)
                    with server.atomic():
                        target.position, target.wxyz = ik.pose()
                orientation = bool(mode.value)
                target.disable_rotations = not orientation
                target_p, target_q = np.array(target.position), np.array(target.wxyz)
                ik.step(target_p, target_q, orientation)
                pe, re = ik.error(target_p, target_q)
                reached = np.linalg.norm(pe) < .001 and (not orientation or np.linalg.norm(re) < .01)
                with server.atomic():
                    for i, node in nodes.items():
                        quat = np.empty(4)
                        mujoco.mju_mat2Quat(quat, data.geom_xmat[i])
                        node.position, node.wxyz = data.geom_xpos[i].copy(), quat
                    actual.position, actual.wxyz = ik.pose()
                    status.content = (f'**{"Target reached" if reached else "Following / target may be unreachable"}**\n\n'
                                      f'Position error: {np.linalg.norm(pe)*1000:.1f} mm\n\n'
                                      f'Orientation error: {np.rad2deg(np.linalg.norm(re)):.1f}° '
                                      f'{"" if orientation else "(not tracked)"}')
                time.sleep(max(0., 1/30 - (time.monotonic() - started)))
        finally:
            server.stop()


def main():
    """Parse the robot path, server address and optional IK mode."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robot', type=Path, default=Path(__file__).parent / '6_dof/robot.yaml')
    parser.add_argument('--end-effector', help='Gripper module ID; inferred for a single gripper')
    parser.add_argument('--mode', choices=('auto', 'position', 'pose'), default='auto')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8080)
    args = parser.parse_args()
    try:
        run(args)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
