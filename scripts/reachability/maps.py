"""Full-pose baseline and checked RM4D adapter, with joint-space witnesses."""
import warnings

import numpy as np
from rm4d import ReachabilityMap4D
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def ordinary_keys(poses, cfg):
    # All three orientation DOFs; periodic RPY bins, with the known Euler seam.
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', UserWarning)
        rpy = Rotation.from_quat(poses[:, 3:]).as_euler('xyz')
    bins = np.asarray(cfg['orientation_bins'])
    angles = rpy + [np.pi, np.pi/2, np.pi]
    orn = np.floor(angles / [2*np.pi, np.pi, 2*np.pi] * bins).astype(np.int32)
    orn[:, 0] %= bins[0]
    orn[:, 2] %= bins[2]
    orn[:, 1] = np.clip(orn[:, 1], 0, bins[1]-1)
    pos = np.floor((poses[:, :3] - [cfg['xy_limits'][0], cfg['xy_limits'][0],
                                  cfg['z_limits'][0]]) / cfg['voxel_m']).astype(np.int32)
    return np.c_[pos, orn]


class CheckedRM4D(ReachabilityMap4D):
    """Use upstream reduction, fixing bounds/acos/poles without changing geometry.

    This is an approximate candidate map because RM65 joint1 is less than 2*pi.
    No query of this class is an executable or exact reachability verdict.
    """
    def __init__(self, cfg):
        super().__init__(xy_limits=cfg['xy_limits'], z_limits=cfg['z_limits'],
                         voxel_res=cfg['voxel_m'], n_bins_theta=cfg['theta_bins'])

    def get_indices_for_ee_pose(self, t):
        p = t[:3, 3]
        z = t[:3, 2]
        if (not np.isfinite(t).all() or
                not self.z_limits[0] <= p[2] < self.z_limits[1]):
            raise IndexError('outside z domain')
        # At the exact pole azimuth is undefined. Use the position azimuth so
        # joint1 rotation still produces one canonical key. Nearby bins remain approximate.
        psi = np.arctan2(z[1], z[0]) if np.linalg.norm(z[:2]) > 1e-8 else np.arctan2(p[1], p[0])
        c, s = np.cos(psi), np.sin(psi)
        x, y = np.array([[c, s], [-s, c]]) @ -p[:2]
        if not all(self.xy_limits[0] <= a < self.xy_limits[1] for a in (x, y)):
            raise IndexError('outside canonical xy domain')
        theta = np.arccos(np.clip(z[2], -1, 1))
        return (int(np.floor((p[2]-self.z_limits[0]) / self.voxel_res)),
                min(self.n_bins_theta-1, int(np.floor(theta/self.theta_res))),
                int(np.floor((x-self.xy_limits[0]) / self.voxel_res)),
                int(np.floor((y-self.xy_limits[0]) / self.voxel_res)))


def collect(groups, keys, ids, q, limits, capacity):
    """Deterministic maximin reservoir in normalized joint space within each cell."""
    span = limits[:, 1] - limits[:, 0]
    for key, sample_id in zip(keys, ids):
        key = tuple(int(x) for x in key)
        if key not in groups:
            groups[key] = [1, [int(sample_id)]]
            continue
        group = groups[key]
        group[0] += 1
        candidates = group[1] + [int(sample_id)]
        if len(candidates) <= capacity:
            group[1] = candidates
            continue
        values = q[candidates] / span
        # Keep the first witness, then spread additional witnesses over joint branches.
        selected = [0]
        while len(selected) < capacity:
            distances = np.min(np.linalg.norm(values[:, None] - values[selected][None], axis=2), axis=1)
            distances[selected] = -1
            selected.append(int(np.argmax(distances)))
        group[1] = [candidates[i] for i in selected]


def pack(groups, dims, capacity):
    keys = sorted(groups)
    reps = np.full((len(keys), capacity), -1, dtype=np.int64)
    counts = np.empty(len(keys), dtype=np.int64)
    for i, key in enumerate(keys):
        counts[i], samples = groups[key]
        reps[i, :len(samples)] = samples
    return dict(keys=np.asarray(keys, dtype=np.int32).reshape(-1, dims),
                representatives=reps, counts=counts)


class MapQuery:
    def __init__(self, data, q, poses, cfg, kind, model):
        self.q, self.poses, self.cfg, self.kind = q, poses, cfg, kind
        self.model = model
        self.groups = {tuple(k): r[r >= 0] for k, r in zip(data['keys'], data['representatives'])}
        self.reduction = CheckedRM4D(cfg) if kind == 'rm4d' else None
        if self.reduction is not None and len(data['keys']):
            self.reduction.map[tuple(data['keys'].T)] = True
        ids = data['representatives'].ravel()
        self.ids = np.unique(ids[ids >= 0])
        self.tree = cKDTree(poses[self.ids, :3]) if len(self.ids) else None

    def key(self, target):
        if self.kind == 'rm4d':
            return self.reduction.get_indices_for_ee_pose(target)
        pose = np.r_[target[:3, 3], Rotation.from_matrix(target[:3, :3]).as_quat()]
        return tuple(ordinary_keys(pose[None], self.cfg)[0])

    def hit(self, target):
        try:
            key = self.key(target)
            return bool(self.reduction.map[key]) if self.reduction is not None else key in self.groups
        except IndexError:
            return False

    def seeds(self, target, count=4):
        if not len(self.ids):
            return []
        try:
            cell_ids = self.groups.get(self.key(target), [])
        except IndexError:
            cell_ids = []
        _, near = self.tree.query(target[:3, 3], k=min(64, len(self.ids)))
        ids = np.unique(np.r_[cell_ids, self.ids[np.atleast_1d(near)]].astype(int))
        rotations = Rotation.from_quat(self.poses[ids, 3:])
        angles = (Rotation.from_matrix(target[:3, :3]) * rotations.inv()).magnitude()
        distances = np.linalg.norm(self.poses[ids, :3] - target[:3, 3], axis=1)
        candidates = [self.q[i].copy() for i in ids]
        scores = list(distances/0.05 + angles/np.deg2rad(15))
        if self.kind == 'rm4d':
            # Reconstruct omitted yaw/roll for cell witnesses, respecting finite limits.
            # These remain seeds; even a transformed exact witness needs collision recheck.
            for sample_id in cell_ids:
                seed = self.q[sample_id].copy()
                old = Rotation.from_quat(self.poses[sample_id, 3:]).as_matrix()
                psi_old = np.arctan2(old[1, 2], old[0, 2])
                psi_new = np.arctan2(target[1, 2], target[0, 2])
                seed[0] += psi_new - psi_old
                seed[0] = (seed[0]+np.pi) % (2*np.pi)-np.pi
                if not self.model.limits[0, 0] <= seed[0] <= self.model.limits[0, 1]:
                    continue
                actual = self.model.fk(seed)
                relative = actual[:3, :3].T @ target[:3, :3]
                seed[5] += np.arctan2(relative[1, 0], relative[0, 0])
                seed[5] = (seed[5]+np.pi) % (2*np.pi)-np.pi
                if np.any(seed < self.model.limits[:, 0]) or np.any(seed > self.model.limits[:, 1]):
                    continue
                actual = self.model.fk(seed)
                score = np.linalg.norm(actual[:3, 3]-target[:3, 3])/0.05 + (
                    Rotation.from_matrix(target[:3, :3] @ actual[:3, :3].T).magnitude()/np.deg2rad(15))
                candidates.append(seed)
                scores.append(score)
        return [candidates[i] for i in np.argsort(scores)[:count]]
