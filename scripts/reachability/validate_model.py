#!/usr/bin/env python3
"""Independent PyBullet FK cross-check, IK round trips, FCL and map contracts."""
import argparse
import tempfile
from pathlib import Path

import fcl
import numpy as np
import pybullet as bullet
from scipy.spatial.transform import Rotation

from model import ROOT, RM65Model, as_pose, pose_matrix
from maps import CheckedRM4D, MapQuery, ordinary_keys, collect, pack
from run import load_config, json_write


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', type=Path, default=Path(__file__).parent / 'config/smoke.json')
    p.add_argument('--save', type=Path, required=True)
    args = p.parse_args()
    cfg = load_config(args.config)
    model = RM65Model(cfg)
    client = bullet.connect(bullet.DIRECT)
    reports = []
    rng = np.random.default_rng(20261104)
    try:
        # Only resolve mesh URIs. Preserve every joint/inertial/origin value verbatim.
        text = model.urdf.read_text().replace('package://rm_description/', str(model.urdf.parent.parent) + '/')
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / 'resolved.urdf'
            path.write_text(text)
            body = bullet.loadURDF(str(path), basePosition=[0, 0, 0], useFixedBase=True,
                                   flags=bullet.URDF_USE_INERTIA_FROM_FILE, physicsClientId=client)
            configs = [np.zeros(6), np.array([0, .5, -1, 0, .5, 0]),
                       np.array([.4, -.6, 1.1, .3, -.7, 1.2]),
                       np.array([-1.2, .7, -.9, 1.4, .6, -2.0]),
                       np.array([3.099, .4, -.8, -.6, .7, 6.279])]
            for q in configs:
                for i, value in enumerate(q):
                    bullet.resetJointState(body, i, value, physicsClientId=client)
                state = bullet.getLinkState(body, 5, computeForwardKinematics=True, physicsClientId=client)
                actual = model.fk(q)
                assert model.exclusion(actual) is None
                # [4:6] is the link frame, [0:2] is the center of mass.
                bt = pose_matrix(np.r_[state[4], state[5]])
                pe = float(np.linalg.norm(actual[:3, 3]-bt[:3, 3]))
                ae = float(Rotation.from_matrix(actual[:3, :3] @ bt[:3, :3].T).magnitude())
                assert pe < 2e-7 and ae < 5e-7, (pe, ae)
                seeds = [np.clip(q+rng.normal(0, .08, 6), *model.limits.T)]
                seeds += list(rng.uniform(*model.limits.T, size=(7, 6)))
                mask = model.collision_mask(q)
                result = model.ik(actual, seeds)
                if not mask:
                    assert result['solution'], result
                reports.append(dict(q=q.tolist(), pose=as_pose(actual).tolist(),
                                    bullet_position_error_m=pe, bullet_angle_error_rad=ae,
                                    com_to_link_origin_m=float(np.linalg.norm(np.array(state[0])-state[4])),
                                    collision_mask=mask, ik=result))
    finally:
        bullet.disconnect(client)
    # Collision engine sanity: overlapping and separated closed triangle meshes.
    box = fcl.Box(.2, .2, .2)
    a = fcl.CollisionObject(box)
    b = fcl.CollisionObject(box, fcl.Transform(np.eye(3), np.array([.1, 0, 0])))
    assert fcl.collide(a, b, fcl.CollisionRequest(), fcl.CollisionResult())
    b.setTranslation(np.array([1., 0, 0]))
    assert not fcl.collide(a, b, fcl.CollisionRequest(), fcl.CollisionResult())
    # Check actual mesh transforms update, using random valid and colliding configs.
    clear, colliding = None, None
    for _ in range(300):
        q = rng.uniform(*model.limits.T)
        mask = model.collision_mask(q)
        if mask:
            colliding = (q.copy(), mask)
        else:
            clear = q.copy()
        if clear is not None and colliding is not None:
            break
    assert clear is not None and colliding is not None
    assert model.collision_mask(clear) == 0
    assert model.collision_mask(colliding[0]) == colliding[1]
    for q in rng.uniform(*model.limits.T, size=(1000, 6)):
        assert model.exclusion(model.fk(q)) is None
    # Position alone lies inside the .61m envelope, but this full orientation is excluded.
    impossible = np.eye(4); impossible[:3, 3] = [0, 0, -.3]
    assert model.exclusion(impossible) == 'outside_orientation_conditioned_wrist_sphere'
    # Generic reduction agrees with upstream; yaw/roll orbits share a key.
    rm = CheckedRM4D(cfg)
    q = np.array([.4, -.6, 1.1, .3, -.7, 1.2])
    t = model.fk(q)
    upstream = super(CheckedRM4D, rm).get_indices_for_ee_pose(t)
    assert rm.get_indices_for_ee_pose(t) == upstream
    for joint, delta in [(0, .5), (5, .9)]:
        changed = q.copy(); changed[joint] += delta
        assert rm.get_indices_for_ee_pose(model.fk(changed)) == rm.get_indices_for_ee_pose(t)
    # Pole orbit remains invariant; lower bound must not truncate into bin zero.
    pole = np.eye(4); pole[:3, 3] = [.3, .1, .4]
    orbit = np.eye(4); orbit[:3, :3] = Rotation.from_euler('z', .7).as_matrix()
    assert rm.get_indices_for_ee_pose(pole) == rm.get_indices_for_ee_pose(orbit @ pole)
    bad = pole.copy(); bad[2, 3] = cfg['z_limits'][0] - 1e-6
    try:
        rm.get_indices_for_ee_pose(bad)
        raise AssertionError('lower bound accepted')
    except IndexError:
        pass
    # Ordinary index must retain wrist roll, and stored representatives reproduce their cells.
    changed = q.copy(); changed[5] += .9
    poses = np.array([as_pose(t), as_pose(model.fk(changed))])
    keys = ordinary_keys(poses, cfg)
    assert not np.array_equal(keys[0], keys[1])
    groups = {}; qs = np.array([q, changed])
    collect(groups, keys, [0, 1], qs, model.limits, cfg['representatives'])
    data = pack(groups, 6, cfg['representatives'])
    query = MapQuery(data, qs, poses, cfg, 'ordinary', model)
    assert query.hit(t) and query.hit(model.fk(changed))
    assert len(query.seeds(t)) == 2
    result = dict(passed=True, cases=reports, mesh_collision_clear_q=clear.tolist(),
                  mesh_collision_positive_q=colliding[0].tolist(), mesh_collision_positive_mask=colliding[1],
                  tests=['independent_Link6_FK', 'multi_start_IK_roundtrip', 'FCL_transforms',
                         'upstream_reduction_agreement', 'yaw_roll_symmetry_within_limits',
                         'pole_and_lower_bound', 'full_orientation_index', 'analytic_pose_exclusion'],
                  note='No firmware/hardware FK validation. Original 1.5708 URDF angles retained.')
    json_write(args.save, result)
    print(f'PASS: {len(reports)} FK cases; model/index/collision contracts; saved {args.save}')


if __name__ == '__main__':
    main()
