"""离线RM65基座到法兰模型；读取固定附件并检查碰撞，不访问设备。"""
import ast
import hashlib
import itertools
import json
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import fcl
import numpy as np
import yaml
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
NAMES = [f'joint{i}' for i in range(1, 7)]


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)


def commit(path):
    return subprocess.check_output(['git', '-C', str(path), 'rev-parse', 'HEAD'], text=True).strip()


def transform(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    t[:3, 3] = xyz
    return t


def pose_matrix(pose):
    pose = np.asarray(pose, dtype=float)
    if pose.shape != (7,) or not np.isfinite(pose).all():
        raise ValueError('pose must be finite x y z qx qy qz qw')
    if not np.isclose(np.linalg.norm(pose[3:]), 1, atol=1e-5):
        raise ValueError('quaternion must have unit norm')
    t = np.eye(4)
    t[:3, :3] = Rotation.from_quat(pose[3:]).as_matrix()
    t[:3, 3] = pose[:3]
    return t


def as_pose(t):
    return np.r_[t[:3, 3], Rotation.from_matrix(t[:3, :3]).as_quat()]


class RM65Model:
    def __init__(self, cfg):
        self.cfg = cfg
        self.urdf = ROOT / cfg['urdf']
        self.xml = ET.parse(self.urdf).getroot()
        all_joints = self.xml.findall('joint')
        by_name = {j.get('name'): j for j in all_joints}
        joints = [by_name[n] for n in NAMES]
        if any(j.get('type') != 'fixed' for j in all_joints if j.get('name') not in NAMES):
            raise ValueError('附件必须使用基准模型中的固定姿态；不支持额外活动关节')
        self.links = ['base_link'] + [f'Link{i}' for i in range(1, 7)]
        self.origins, self.urdf_limits, self.joint_description = [], [], []
        for i, j in enumerate(joints):
            if (j.attrib['type'] != 'revolute' or
                    j.find('parent').attrib['link'] != self.links[i] or
                    j.find('child').attrib['link'] != self.links[i+1] or
                    j.find('axis').attrib['xyz'] != '0 0 1'):
                raise ValueError('Unsupported chain/axis; inspect changed model before adapting')
            o = j.find('origin').attrib
            self.joint_description.append(dict(joint=j.attrib['name'], parent=self.links[i],
                                              child=self.links[i+1], xyz=o['xyz'], rpy=o['rpy'],
                                              axis=j.find('axis').attrib['xyz']))
            self.origins.append(transform(np.fromstring(o['xyz'], sep=' '),
                                          np.fromstring(o['rpy'], sep=' ')))
            lim = j.find('limit').attrib
            self.urdf_limits.append([float(lim['lower']), float(lim['upper'])])
        self.urdf_limits = np.asarray(self.urdf_limits)
        planning = yaml.safe_load((ROOT / cfg['planning_limits']).read_text())['joint_limits']
        self.planning_limits = np.array([[planning[n].get('min_position', -np.inf),
                                         planning[n].get('max_position', np.inf)]
                                        if planning[n].get('has_position_limits', True)
                                        else [-np.inf, np.inf] for n in NAMES])
        source = ast.parse((ROOT / cfg['interface_contract']).read_text())
        caps = next(ast.literal_eval(n.value) for n in source.body
                    if isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and
                       t.id == 'ARM_LIMITS' for t in n.targets))
        self.interface_limits = np.c_[-np.array(caps), caps]
        self.limits = np.c_[np.maximum.reduce([self.urdf_limits[:, 0], self.planning_limits[:, 0],
                                              self.interface_limits[:, 0]]),
                            np.minimum.reduce([self.urdf_limits[:, 1], self.planning_limits[:, 1],
                                              self.interface_limits[:, 1]])]
        if not np.all(self.limits[:, 0] < self.limits[:, 1]):
            raise ValueError('Empty joint range')
        # All 15 nonadjacent pairs are checked, including upstream SRDF "Never" pairs.
        self.pairs = [(i, j) for i, j in itertools.combinations(range(7), 2) if j-i > 1]
        srdf = ET.parse(ROOT / cfg['srdf']).getroot()
        disabled = {frozenset((e.attrib['link1'], e.attrib['link2']))
                    for e in srdf.findall('disable_collisions')}
        self.srdf_bits = sum(1 << k for k, (i, j) in enumerate(self.pairs)
                             if frozenset((self.links[i], self.links[j])) not in disabled)
        # 六轴FK始终返回基座到法兰；附件的固定链只用于碰撞，不改变地图末端定义。
        child_joint = {j.find('child').get('link'): j for j in all_joints}
        def attachment_frame(name):
            if name in self.links:
                return self.links.index(name), np.eye(4)
            j = child_joint[name]
            owner, parent = attachment_frame(j.find('parent').get('link'))
            o = j.find('origin')
            local = np.eye(4) if o is None else transform(
                np.fromstring(o.get('xyz', '0 0 0'), sep=' '),
                np.fromstring(o.get('rpy', '0 0 0'), sep=' '))
            return owner, parent @ local
        self.collision_links = list(self.links) + [l.get('name') for l in self.xml.findall('link')
            if l.get('name') not in self.links and l.find('collision') is not None]
        self.attachment_pairs = [(i, j) for i, j in itertools.combinations(range(len(self.collision_links)), 2)
            if j >= 7 and frozenset((self.collision_links[i], self.collision_links[j])) not in disabled]
        self.mesh_paths, self.objects, self.collision_origins, self.collision_owners = [], [], [], []
        for name in self.collision_links:
            collisions = self.xml.findall(f"link[@name='{name}']/collision")
            if len(collisions) != 1:
                raise ValueError('当前模型读取器要求每个碰撞连杆恰好一个几何体')
            collision = collisions[0]
            shape = collision.find('geometry')
            mesh, box = shape.find('mesh'), shape.find('box')
            if mesh is not None:
                filename = mesh.attrib['filename']
                if not filename.startswith('package://rm_description/'):
                    raise ValueError('Unsupported mesh URI')
                path = self.urdf.parent.parent / filename.split('package://rm_description/')[1]
                self.mesh_paths.append(path)
                raw = path.read_bytes()
                count = int.from_bytes(raw[80:84], 'little')
                if len(raw) != 84 + count * 50:
                    raise ValueError('Expected binary STL; inspect mesh format')
                dtype = np.dtype([('normal', '<f4', (3,)), ('v', '<f4', (3, 3)), ('attr', '<u2')])
                vertices = np.frombuffer(raw, dtype=dtype, offset=84)['v'].reshape(-1, 3).astype(float)
                vertices *= np.fromstring(mesh.attrib.get('scale', '1 1 1'), sep=' ')
                geometry = fcl.BVHModel()
                geometry.beginModel(len(vertices), count)
                geometry.addSubModel(vertices, np.arange(count*3).reshape(-1, 3))
                geometry.endModel()
            elif box is not None:
                geometry = fcl.Box(*np.fromstring(box.get('size'), sep=' '))
            else:
                raise ValueError('碰撞模型仅支持STL三角网格和盒体，禁止忽略未知几何')
            self.objects.append(fcl.CollisionObject(geometry))
            owner, local = attachment_frame(name)
            self.collision_owners.append(owner)
            o = collision.find('origin')
            origin = transform() if o is None else transform(
                np.fromstring(o.attrib.get('xyz', '0 0 0'), sep=' '),
                np.fromstring(o.attrib.get('rpy', '0 0 0'), sep=' '))
            self.collision_origins.append(local @ origin)
        self.request = fcl.CollisionRequest(num_max_contacts=1, enable_contact=False)
        # Triangle inequality bound about the first joint origin, independent of sampling.
        self.bound_center = self.origins[0][:3, 3]
        self.bound_radius = sum(np.linalg.norm(o[:3, 3]) for o in self.origins[1:])
        self.wrist_center_radius = sum(np.linalg.norm(o[:3, 3]) for o in self.origins[1:-1])
        # Express the last joint translation in its zero child frame. Unknown q6
        # only rotates its transverse part; the axial part is invariant.
        last_offset = self.origins[-1][:3, :3].T @ self.origins[-1][:3, 3]
        self.wrist_axial = float(last_offset[2])
        self.wrist_lateral = float(np.linalg.norm(last_offset[:2]))

    def exclusion(self, target, position_tolerance=0.001, angle_tolerance=np.deg2rad(.5)):
        """Conservative position/orientation necessary conditions, including IK tolerances."""
        if np.linalg.norm(target[:3, 3]-self.bound_center) > self.bound_radius + position_tolerance + 1e-9:
            return 'outside_position_sphere'
        center = target[:3, 3] - target[:3, 2]*self.wrist_axial
        margin = self.wrist_lateral + position_tolerance + 2*abs(self.wrist_axial)*np.sin(angle_tolerance/2)
        if np.linalg.norm(center-self.bound_center) > self.wrist_center_radius + margin + 1e-9:
            return 'outside_orientation_conditioned_wrist_sphere'
        return None

    def frames(self, q):
        t = np.eye(4)
        frames = [t.copy()]
        for origin, angle in zip(self.origins, q):
            c, s = np.cos(angle), np.sin(angle)
            rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])
            t = t @ origin
            t[:3, :3] = t[:3, :3] @ rz
            frames.append(t.copy())
        return frames

    def fk(self, q):
        return self.frames(q)[-1]

    def collision_mask(self, q, frames=None):
        frames = self.frames(q) if frames is None else frames
        for obj, owner, origin in zip(self.objects, self.collision_owners, self.collision_origins):
            t = frames[owner] @ origin
            obj.setTransform(fcl.Transform(t[:3, :3], t[:3, 3]))
        mask = 0
        for k, (i, j) in enumerate(self.pairs):
            if fcl.collide(self.objects[i], self.objects[j], self.request, fcl.CollisionResult()):
                mask |= 1 << k
        # 原有15个裸臂碰撞位保持兼容；第15位汇总附件碰撞，适配现有uint32采样格式。
        for i, j in self.attachment_pairs:
            if fcl.collide(self.objects[i], self.objects[j], self.request, fcl.CollisionResult()):
                mask |= 1 << 15
                break
        return mask

    def valid(self, q):
        return (np.isfinite(q).all() and np.all(q >= self.limits[:, 0]) and
                np.all(q <= self.limits[:, 1]) and self.collision_mask(q) == 0)

    def ik(self, target, seeds, max_evaluations=160, position_tolerance=0.001,
           angle_tolerance=np.deg2rad(0.5)):
        def residual(q):
            actual = self.fk(q)
            rot = Rotation.from_matrix(target[:3, :3] @ actual[:3, :3].T).as_rotvec()
            return np.r_[(actual[:3, 3] - target[:3, 3]) / 0.3, rot]
        best = None
        attempts = []
        for seed in seeds:
            result = least_squares(residual, np.clip(seed, *self.limits.T),
                                   bounds=tuple(self.limits.T), max_nfev=max_evaluations,
                                   ftol=1e-8, xtol=1e-8, gtol=1e-8)
            q = result.x
            t = self.fk(q)
            pe = float(np.linalg.norm(t[:3, 3] - target[:3, 3]))
            ae = float(Rotation.from_matrix(target[:3, :3] @ t[:3, :3].T).magnitude())
            mask = self.collision_mask(q)
            accepted = bool(pe <= position_tolerance and ae <= angle_tolerance and
                            np.all(q >= self.limits[:, 0]) and np.all(q <= self.limits[:, 1]) and not mask)
            attempt = dict(q=q.tolist(), position_error_m=pe, angle_error_rad=ae,
                           collision_mask=mask, accepted=accepted, nfev=result.nfev)
            attempts.append(attempt)
            if accepted:
                best = attempt
                break
        return dict(status='verified_endpoint' if best else 'unknown_ik_budget_exhausted',
                    solution=best, attempts=attempts)

    def metadata(self):
        inputs = [self.urdf, ROOT / self.cfg['planning_limits'], ROOT / self.cfg['srdf'],
                  ROOT / self.cfg['interface_contract'], *self.mesh_paths]
        return dict(base='base_link', tip='Link6', joint_names=NAMES, units='m,rad,xyzw',
                    urdf_limits=self.urdf_limits.tolist(), planning_limits=self.planning_limits.tolist(),
                    interface_limits=self.interface_limits.tolist(), effective_limits=self.limits.tolist(),
                    collision_engine='python-fcl triangle BVH/box, arm nonadjacent plus SRDF-enabled attachment pairs',
                    attachment_collision_pairs=[[self.collision_links[i], self.collision_links[j]] for i,j in self.attachment_pairs],
                    collision_mask_layout='bits 0..14 arm pairs; bit 15 any attachment collision',
                    collision_pairs=[[self.links[i], self.links[j]] for i, j in self.pairs],
                    srdf_active_pair_bits=self.srdf_bits,
                    source_hashes={str(p.relative_to(ROOT)): digest(p) for p in inputs},
                    official_commit=commit(ROOT / self.cfg.get('urdf_git_root',
                                                              str(self.urdf.parent.parent.relative_to(ROOT)))),
                    hardware_confirmation='Standard Link6; saved controller DH used. Camera rotation/XY remain historical; no current hardware check implied')
