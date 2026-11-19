"""固定第六轴，求解保持相机光心与光轴的五轴视点。"""
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


QUARTER_TURN = np.pi / 2


def wrist_slot(value):
    return int(round(value / QUARTER_TURN) % 4) * 90


def is_discrete(value, tolerance=1e-5):
    return np.isfinite(value) and abs(value - round(value / QUARTER_TURN) * QUARTER_TURN) <= tolerance


def rotation_z(value):
    cosine, sine = np.cos(value), np.sin(value)
    return np.array([[cosine, -sine, 0.], [sine, cosine, 0.], [0., 0., 1.]])


class DiscreteWrist:
    def __init__(self, origins, limits):
        self.origins = np.asarray(origins)
        self.limits = np.asarray(limits)
        self.wrist_values = tuple(index * QUARTER_TURN for index in range(-4, 5)
                                  if self.limits[5, 0] <= index * QUARTER_TURN <= self.limits[5, 1])

    @classmethod
    def from_urdf(cls, text, interface_limits):
        xml = ET.fromstring(text)
        origins, limits = [], []
        for index, cap in enumerate(interface_limits, 1):
            joint = xml.find(f"joint[@name='joint{index}']")
            parent = 'base_link' if index == 1 else f'Link{index-1}'
            if (joint is None or joint.get('type') != 'revolute' or
                    joint.find('parent').get('link') != parent or
                    joint.find('child').get('link') != f'Link{index}' or
                    not np.allclose(np.fromstring(joint.find('axis').get('xyz'), sep=' '), [0, 0, 1])):
                raise ValueError('Expected calibrated RM65 base_link to Link6 chain')
            origin = joint.find('origin')
            transform = np.eye(4)
            transform[:3, 3] = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
            transform[:3, :3] = Rotation.from_euler('xyz', np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')).as_matrix()
            limit = joint.find('limit')
            origins.append(transform)
            limits.append((max(float(limit.get('lower')), -cap), min(float(limit.get('upper')), cap)))
        return cls(origins, limits)

    def camera_offsets(self, flange_camera):
        offsets = {}
        for slot in range(4):
            local = np.eye(4)
            local[:3, :3] = rotation_z(slot * QUARTER_TURN)
            offsets[slot * 90] = self.origins[5] @ local @ flange_camera
        return offsets

    def solve(self, camera_goal, flange_camera, seeds, current, dq_limit, margin,
              *, max_evaluations=24, deadline=None):
        import time

        current = np.asarray(current)
        caps = np.min(np.abs(self.limits), axis=1) * (1. - margin)
        low = np.maximum(-caps, current - dq_limit)
        high = np.minimum(caps, current + dq_limit)
        if np.any(low[:5] >= high[:5]):
            return
        slots = {}
        for value in sorted(self.wrist_values, key=lambda angle: abs(angle - current[5])):
            if low[5] <= value <= high[5]:
                slots.setdefault(wrist_slot(value), value)
        offsets = self.camera_offsets(flange_camera)
        camera_flange = np.linalg.inv(flange_camera)
        point, axis = camera_goal[:3, 3], camera_goal[:3, 2]
        inverse_scale = 1. / .30
        found = []
        for seed in seeds:
            for slot, value in slots.items():
                if deadline is not None and time.monotonic() >= deadline:
                    return
                offset = offsets[slot]
                cached = None

                def evaluate(arm):
                    nonlocal cached
                    if cached is None or not np.array_equal(arm, cached[0]):
                        transform = np.eye(4)
                        pivots, axes = [], []
                        for origin, joint in zip(self.origins, arm):
                            transform = transform @ origin
                            pivots.append(transform[:3, 3].copy())
                            axes.append(transform[:3, 2].copy())
                            transform[:3, :3] = transform[:3, :3] @ rotation_z(joint)
                        camera = transform @ offset
                        position = camera[:3, 3]
                        direction = camera[:3, 2]
                        residual = np.r_[(position - point) * inverse_scale, direction - axis]
                        jacobian = np.vstack((np.cross(axes, position - np.asarray(pivots)).T * inverse_scale,
                                              np.cross(axes, direction).T))
                        cached = arm.copy(), residual, jacobian, camera
                    return cached

                result = least_squares(lambda arm: evaluate(arm)[1],
                                       np.clip(seed[:5], low[:5], high[:5]),
                                       jac=lambda arm: evaluate(arm)[2], bounds=(low[:5], high[:5]),
                                       max_nfev=max_evaluations, ftol=1e-5, gtol=1e-5, xtol=1e-5)
                _, residual, _, camera = evaluate(result.x)
                if np.linalg.norm(residual[:3]) > .0008 * inverse_scale or np.linalg.norm(residual[3:]) > .006:
                    continue
                joints = np.r_[result.x, value]
                if any(np.max(np.abs(joints - previous)) < .02 for previous in found):
                    continue
                found.append(joints)
                relative = camera_goal[:3, :3].T @ camera[:3, :3]
                roll_deg = float(np.rad2deg(np.arctan2(relative[1, 0], relative[0, 0])))
                yield joints, camera, camera @ camera_flange, roll_deg
