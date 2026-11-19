#!/usr/bin/env python3
"""Audit recorded random samples and index coverage without changing their generator.

The generator fingerprints every source file in scripts/reachability. Keep this
post-sampling analysis outside that directory to preserve original provenance.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent / 'reachability'))
from model import RM65Model, pose_matrix, as_pose
from maps import CheckedRM4D, ordinary_keys
from run import init_run, load_config, read_raw, shards, json_write


def reduced_keys(poses, cfg):
    """Vectorized audit formula; cross-checked against production for held-out rows."""
    p = poses[:, :3]
    z = Rotation.from_quat(poses[:, 3:]).as_matrix()[:, :, 2]
    psi = np.where(np.linalg.norm(z[:, :2], axis=1) > 1e-8,
                   np.arctan2(z[:, 1], z[:, 0]), np.arctan2(p[:, 1], p[:, 0]))
    c, s = np.cos(psi), np.sin(psi)
    xy = np.c_[-c*p[:, 0]-s*p[:, 1], s*p[:, 0]-c*p[:, 1]]
    theta = np.arccos(np.clip(z[:, 2], -1, 1))
    return np.c_[np.floor((p[:, 2]-cfg['z_limits'][0])/cfg['voxel_m']).astype(int),
                 np.minimum(cfg['theta_bins']-1, np.floor(theta/(np.pi/cfg['theta_bins'])).astype(int)),
                 np.floor((xy-cfg['xy_limits'][0])/cfg['voxel_m']).astype(int)]


def rows_as_bytes(keys):
    keys = np.ascontiguousarray(keys, dtype=np.int32)
    return keys.view(np.dtype((np.void, keys.dtype.itemsize*keys.shape[1]))).ravel()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--heldout', type=int, default=6000)
    parser.add_argument('--seed', type=int, default=742065)
    args = parser.parse_args()
    cfg = load_config(args.config)
    model = RM65Model(cfg)
    manifest = init_run(args.out, cfg, model)
    raw = read_raw(args.out)
    verification = json.loads((args.out/'verification.json').read_text())
    if not verification['passed'] or not verification['full'] or verification['checked_rows'] != len(raw['q']):
        raise ValueError('Require successful full production verification first')
    # Exact recovery checks the actual random stream, chunk order and degree/radian contract.
    for i, path in enumerate(shards(args.out)):
        rng = np.random.default_rng(np.random.SeedSequence([cfg['seed'], i]))
        expected = rng.uniform(*model.limits.T, size=(cfg['chunk_size'], 6))
        with np.load(path, allow_pickle=False) as data:
            if not np.array_equal(data['q'], expected):
                raise ValueError(f'Random stream mismatch at {path.name}')
    valid = (raw['collision_mask'] == 0) & raw['within_limits']
    norms = np.linalg.norm(raw['pose'][:, 3:], axis=1)
    if np.max(np.abs(norms-1)) > 1e-10:
        raise ValueError('Nonunit recorded quaternion')
    result = dict(fingerprint=manifest['fingerprint'], samples=len(valid),
        valid_samples=int(np.sum(valid)), colliding_samples=int(np.sum(raw['collision_mask'] != 0)),
        outside_limits=int(np.sum(~raw['within_limits'])), random_stream_exact=True,
        quaternion_max_norm_error=float(np.max(np.abs(norms-1))),
        collision_pair_counts={f'{a}:{b}': int(np.sum((raw['collision_mask'] & (1 << k)) != 0))
                               for k, (a, b) in enumerate(manifest['model']['collision_pairs'])},
        joint_observed_min=raw['q'].min(axis=0).tolist(), joint_observed_max=raw['q'].max(axis=0).tolist(),
        step=100000, coverage=[], indexes={}, heldout_seed=args.seed, heldout_count=args.heldout)
    tick = np.arange(100000, len(valid)+1, 100000)
    if not len(tick) or tick[-1] != len(valid):
        tick = np.r_[tick, len(valid)]
    model_reduction = CheckedRM4D(cfg)
    all_keys = dict(ordinary=ordinary_keys(raw['pose'], cfg), rm4d=reduced_keys(raw['pose'], cfg))
    for i in np.linspace(0, len(valid)-1, min(2000, len(valid)), dtype=int):
        if tuple(all_keys['rm4d'][i]) != model_reduction.get_indices_for_ee_pose(pose_matrix(raw['pose'][i])):
            raise ValueError('Audit reduction differs from production')
    for total in tick:
        entry = dict(samples=int(total), valid_samples=int(np.sum(valid[:total])))
        for kind, keys in all_keys.items():
            entry[kind+'_cells'] = len(np.unique(rows_as_bytes(keys[:total][valid[:total]])))
        if result['coverage']:
            for kind in all_keys:
                entry[kind+'_new_cells'] = entry[kind+'_cells'] - result['coverage'][-1][kind+'_cells']
        result['coverage'].append(entry)
    for kind, keys in all_keys.items():
        with np.load(args.out/f'{kind}.npz', allow_pickle=False) as data:
            if str(data['fingerprint']) != manifest['fingerprint']:
                raise ValueError('Stale index fingerprint')
            unique, counts = np.unique(keys[valid].astype(np.int32), axis=0, return_counts=True)
            if not np.array_equal(unique, data['keys']) or not np.array_equal(counts, data['counts']):
                raise ValueError('Index keys/counts do not match raw valid samples')
            reps = data['representatives']
            nonempty = reps >= 0
            if np.any(reps[nonempty] >= len(valid)) or not np.all(valid[reps[nonempty]]):
                raise ValueError('Invalid representative sample')
            for column in range(reps.shape[1]):
                exists = reps[:, column] >= 0
                if not np.array_equal(keys[reps[exists, column]], data['keys'][exists]):
                    raise ValueError('Representative assigned to wrong cell')
            result['indexes'][kind] = dict(cells=len(unique), count_sum=int(counts.sum()),
                representatives=int(nonempty.sum()), mean_samples_per_cell=float(np.mean(counts)),
                singleton_cells=int(np.sum(counts == 1)), keys_counts_representatives_passed=True)
    # A larger held-out FK suite estimates recall without treating IK failure as truth.
    # Includes uniform q, first-axis boundaries and near-wrist-singular configurations.
    rng = np.random.default_rng(args.seed)
    target_q, labels = [], []
    for group in range(3):
        wanted = args.heldout//3 + (1 if group < args.heldout % 3 else 0)
        accepted = 0
        while accepted < wanted:
            q = rng.uniform(*model.limits.T)
            if group == 1:
                q[0] = rng.choice([-1, 1])*(model.limits[0, 1]-rng.uniform(0, .005))
            elif group == 2:
                q[4] = rng.uniform(-1e-4, 1e-4)
            if model.valid(q):
                target_q.append(q); labels.append(group); accepted += 1
    poses = np.array([as_pose(model.fk(q)) for q in target_q])
    labels = np.array(labels)
    result['heldout_recall'] = {}
    miss_records = []
    for kind in all_keys:
        keys = ordinary_keys(poses, cfg) if kind == 'ordinary' else reduced_keys(poses, cfg)
        with np.load(args.out/f'{kind}.npz', allow_pickle=False) as data:
            hits = np.isin(rows_as_bytes(keys), rows_as_bytes(data['keys']))
        result['heldout_recall'][kind] = dict(hits=int(hits.sum()), total=len(hits), recall=float(hits.mean()),
            by_source={name: dict(total=int(np.sum(labels == i)), hits=int(hits[labels == i].sum()),
                                 recall=float(hits[labels == i].mean())) for i, name in
                       enumerate(('uniform_q', 'joint1_boundary', 'wrist_singular'))})
        if kind == 'rm4d':
            with np.load(args.out/'rm4d.npz', allow_pickle=False) as data:
                occupied = set(map(tuple, data['keys']))
            offsets = [(a, b, c, d) for a in (-1, 0, 1) for b in (-1, 0, 1)
                       for c in (-1, 0, 1) for d in (-1, 0, 1) if (a, b, c, d) != (0, 0, 0, 0)]
            for index in np.flatnonzero(~hits):
                pose, key = poses[index], tuple(int(v) for v in keys[index])
                z_axis = Rotation.from_quat(pose[3:]).as_matrix()[:, 2]
                psi = (np.arctan2(z_axis[1], z_axis[0]) if np.linalg.norm(z_axis[:2]) > 1e-8
                       else np.arctan2(pose[1], pose[0]))
                near = sum(tuple(key[d] + delta[d] for d in range(4)) in occupied for delta in offsets)
                miss_records.append(dict(test_index=int(index),
                    source=('uniform_q', 'joint1_boundary', 'wrist_singular')[int(labels[index])],
                    q_rad=target_q[index].tolist(), pose_base_to_link6_xyzw=pose.tolist(),
                    rm4d_key=list(key), z_axis=z_axis.tolist(), psi_rad=float(psi),
                    theta_rad=float(np.arccos(np.clip(z_axis[2], -1, 1))),
                    canonical_xy=[float(-np.cos(psi)*pose[0]-np.sin(psi)*pose[1]),
                                  float(np.sin(psi)*pose[0]-np.cos(psi)*pose[1])],
                    occupied_cells_in_chebyshev_1=int(near)))
    # Plot convergence together with conditional recall. Position projections alone hide missing orientations.
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.5))
    for kind in all_keys:
        axes[0].plot(tick/1e6, [r[kind+'_cells'] for r in result['coverage']], marker='.', label=kind)
        x = np.arange(3)
        values = [r['recall'] for r in result['heldout_recall'][kind]['by_source'].values()]
        axes[1].bar(x + (-.18 if kind == 'ordinary' else .18), values, width=.36, label=kind)
    axes[0].set(xlabel='Attempted joint samples [million]', ylabel='Occupied full-pose / reduced cells',
                title='Coverage growth (same raw samples)')
    axes[1].set(xticks=np.arange(3), xticklabels=['uniform q', 'joint1 boundary', 'wrist singular'],
                ylim=(0, 1), ylabel='Held-out reachable-pose recall', title=f'{args.heldout} fresh collision-free FK witnesses')
    for ax in axes:
        ax.legend(); ax.grid(axis='y', alpha=.2)
    fig.tight_layout(); fig.savefig(args.out/'coverage.png', dpi=160); plt.close(fig)
    json_write(args.out/'dataset_audit.json', result)
    json_write(args.out/'rm4d_heldout_misses.json', dict(seed=args.seed, count=len(miss_records),
        definition='Independent collision-free FK witnesses with an unoccupied exact four-dimensional RM4D key; an absent key remains unknown.',
        records=miss_records))
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
