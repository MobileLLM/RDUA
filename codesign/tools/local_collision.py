"""Proximity residuals for local IK, isolated from the live simulator model."""

import copy

import mujoco
import numpy as np


class CollisionAvoidance:
    clearance_m = .005
    detection_margin_m = .02
    weight = 10.

    def __init__(self, model, baseline, dofs, fingers, contact_body):
        # Positive-distance contacts provide gradients before intersection. The
        # copied model keeps authored masks/exclusions and cannot change live physics.
        self.model = copy.copy(model)
        self.model.geom_margin[:] = np.maximum(model.geom_margin, self.detection_margin_m)
        self.model.pair_margin[:] = np.maximum(model.pair_margin, self.detection_margin_m)
        self.data = mujoco.MjData(self.model)
        mujoco.mj_copyData(self.data, self.model, baseline)
        self.dofs, self.fingers, self.contact_body = dofs, fingers, contact_body
        self.robot_bodies = {b for b in range(model.nbody) if (model.body(b).name or '').startswith('robot/')}
        self.ja, self.jb = np.zeros((3, model.nv)), np.zeros((3, model.nv))

    def terms(self):
        """Return separation deficits and their joint-space distance Jacobians."""
        model, data = self.model, self.data
        errors, rows = [], []
        for contact in data.contact:
            a, b = (int(model.geom_bodyid[g]) for g in contact.geom)
            if a not in self.robot_bodies and b not in self.robot_bodies:
                continue
            intended = (a in self.fingers and b == self.contact_body or
                        b in self.fingers and a == self.contact_body)
            clearance = 0. if intended else self.clearance_m
            deficit = clearance - float(contact.dist)
            if deficit <= 0:
                continue
            mujoco.mj_jac(model, data, self.ja, None, contact.pos, a)
            mujoco.mj_jac(model, data, self.jb, None, contact.pos, b)
            # The normal points from geom 1 to geom 2. Both bodies may move,
            # so self-collision needs their relative point Jacobian.
            row = (contact.frame[:3] @ (self.jb - self.ja))[self.dofs]
            if np.linalg.norm(row) < 1e-10:
                # This chain cannot affect the pair. The final contact check
                # still rejects penetration involving fixed or other robot links.
                continue
            errors.append(deficit)
            rows.append(row)
        return np.asarray(errors), np.asarray(rows).reshape(len(rows), len(self.dofs))
