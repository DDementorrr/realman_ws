#!/usr/bin/env python3
"""Reproducible offline sampling, indexing and endpoint validation for RM65."""
import argparse
import contextlib
import fcntl
import importlib.metadata
import json
import os
import platform
import signal
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from model import ROOT, RM65Model, as_pose, canonical, commit, digest, pose_matrix
from maps import CheckedRM4D, MapQuery, collect, ordinary_keys, pack

HERE = Path(__file__).resolve().parent


def json_write(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(path.suffix + '.tmp')
    temp.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + '\n')
    os.replace(temp, path)


def npz_write(path, **arrays):
    path = Path(path)
    with path.with_suffix('.tmp').open('wb') as stream:
        np.savez_compressed(stream, **arrays)
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(path.with_suffix('.tmp'), path)


def load_config(path):
    cfg = json.loads(Path(path).read_text())
    for k in ('samples', 'chunk_size', 'representatives', 'theta_bins'):
        if not isinstance(cfg[k], int) or cfg[k] <= 0:
            raise ValueError(f'{k} must be a positive integer')
    if cfg['seed'] < 0 or cfg['voxel_m'] <= 0 or len(cfg['orientation_bins']) != 3:
        raise ValueError('Invalid seed or map resolution')
    if any(not isinstance(x, int) or x < 1 for x in cfg['orientation_bins']):
        raise ValueError('Invalid orientation bins')
    return cfg


def metadata(cfg, model):
    import hashlib
    import rm4d
    repo = Path(cfg['rm4d_repo']).resolve()
    if repo not in Path(rm4d.__file__).resolve().parents:
        raise ValueError('Installed rm4d differs from config rm4d_repo')
    sampling_cfg = {k: v for k, v in cfg.items() if k != 'samples'}
    value = dict(schema=1, config=sampling_cfg, model=model.metadata(),
                 code={p.name: digest(p) for p in HERE.iterdir() if p.suffix in ('.py', '.cpp', '.sh')},
                 rm4d_commit=commit(repo),
                 rm4d_source_hashes={str(p.relative_to(repo)): digest(p)
                                     for p in (repo / 'rm4d').rglob('*.py')},
                 environment=dict(python=sys.version, platform=platform.platform(),
                     packages={n: importlib.metadata.version(n) for n in
                               ('numpy', 'scipy', 'pybullet', 'python-fcl', 'matplotlib', 'PyYAML', 'tqdm', 'rm4d')}))
    value['fingerprint'] = hashlib.sha256(canonical(value).encode()).hexdigest()
    return value


def init_run(out, cfg, model):
    out.mkdir(parents=True, exist_ok=True)
    expected = metadata(cfg, model)
    path = out / 'manifest.json'
    if path.exists():
        previous = json.loads(path.read_text())
        if previous['fingerprint'] != expected['fingerprint']:
            raise ValueError('Model/config/code/environment mismatch: use a NEW output directory; '
                             'use replay to recompute original q under changed model/limits')
    else:
        if list(out.glob('samples-*.npz')):
            raise ValueError('Raw shards without a manifest')
        json_write(path, expected)
    return expected


@contextlib.contextmanager
def locked(out):
    out.mkdir(parents=True, exist_ok=True)
    with (out / '.lock').open('a') as f:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        yield


def shards(out):
    return sorted(out.glob('samples-*.npz'))


def read_raw(out):
    paths = shards(out)
    if not paths:
        raise ValueError('No completed sample shards')
    manifest = json.loads((out / 'manifest.json').read_text())
    checksums = json.loads((out / 'checksums.json').read_text())
    result = {k: [] for k in ('q', 'pose', 'collision_mask', 'within_limits')}
    for i, path in enumerate(paths):
        if path.name != f'samples-{i:06d}.npz' or digest(path) != checksums.get(path.name):
            raise ValueError(f'Corrupt/noncontiguous raw shard: {path}')
        with np.load(path, allow_pickle=False) as d:
            if str(d['fingerprint']) != manifest['fingerprint']:
                raise ValueError('Raw shard fingerprint mismatch')
            for key in result:
                result[key].append(d[key])
    return {k: np.concatenate(v) for k, v in result.items()}


def progress(out, event):
    event['utc'] = datetime.now(timezone.utc).isoformat()
    with (out / 'progress.jsonl').open('a') as f:
        f.write(canonical(event) + '\n')
        f.flush()
        os.fsync(f.fileno())
    json_write(out / 'status.json', event)
    print(canonical(event), flush=True)


def sample(args, cfg, model):
    out = args.out
    with locked(out):
        manifest = init_run(out, cfg, model)
        total = args.samples or cfg['samples']
        # Fixed size shards make extension and deterministic restart independent of wall time.
        if total % cfg['chunk_size']:
            raise ValueError('samples must be a multiple of chunk_size')
        existing = shards(out)
        expected_names = [f'samples-{i:06d}.npz' for i in range(len(existing))]
        if [p.name for p in existing] != expected_names:
            raise ValueError('Noncontiguous shards; do not silently skip missing data')
        if len(existing)*cfg['chunk_size'] > total:
            raise ValueError('Existing sample count exceeds requested budget')
        stopped = [False]
        def stop(*_):
            stopped[0] = True
            print('Stop requested; committing current bounded chunk before exit.', flush=True)
        signal.signal(signal.SIGINT, stop)
        signal.signal(signal.SIGTERM, stop)
        checksum_path = out / 'checksums.json'
        checksums = json.loads(checksum_path.read_text()) if checksum_path.exists() else {}
        for path in existing:
            if path.name in checksums and digest(path) != checksums[path.name]:
                raise ValueError(f'Corrupt shard: {path}')
            checksums[path.name] = digest(path)
            with np.load(path, allow_pickle=False) as d:
                if len(d['q']) != cfg['chunk_size'] or str(d['fingerprint']) != manifest['fingerprint']:
                    raise ValueError(f'Invalid shard: {path}')
        start = time.perf_counter()
        for i in range(len(existing), total // cfg['chunk_size']):
            tick = time.perf_counter()
            rng = np.random.default_rng(np.random.SeedSequence([cfg['seed'], i]))
            q = rng.uniform(*model.limits.T, size=(cfg['chunk_size'], 6))
            poses = np.empty((len(q), 7))
            masks = np.empty(len(q), np.uint32)
            for j, config in enumerate(q):
                frames = model.frames(config)
                poses[j] = as_pose(frames[-1])
                masks[j] = model.collision_mask(config, frames)
            path = out / f'samples-{i:06d}.npz'
            npz_write(path, q=q, pose=poses, collision_mask=masks,
                      within_limits=np.ones(len(q), dtype=bool),
                      fingerprint=np.array(manifest['fingerprint']), chunk_seconds=np.array(time.perf_counter()-tick))
            checksums[path.name] = digest(path)
            json_write(checksum_path, checksums)
            elapsed = time.perf_counter()-tick
            progress(out, dict(stage='sample', completed=(i+1)*cfg['chunk_size'], requested=total,
                               chunk=i, chunk_seconds=elapsed, samples_per_second=len(q)/elapsed,
                               collision_free_in_chunk=int(np.sum(masks == 0)),
                               eta_seconds=(total-(i+1)*len(q))/(len(q)/elapsed),
                               session_seconds=time.perf_counter()-start))
            if stopped[0]:
                progress(out, dict(stage='paused_after_chunk', completed=(i+1)*len(q), requested=total))
                return
        progress(out, dict(stage='sampling_complete', completed=total, requested=total,
                           next='Run verify, then index/evaluate/visualize explicitly.'))


def index(args, cfg, model):
    with locked(args.out):
        manifest = init_run(args.out, cfg, model)
        raw = read_raw(args.out)
        q, poses = raw['q'], raw['pose']
        ids = np.flatnonzero((raw['collision_mask'] == 0) & raw['within_limits'])
        stats = dict(samples=len(q), collision_free=len(ids), fingerprint=manifest['fingerprint'],
                     policy='all_nonadjacent_triangle_mesh_pairs', shared_raw_bytes=sum(p.stat().st_size for p in shards(args.out)),
                     raw_sampling_seconds=sum(float(np.load(p)['chunk_seconds']) for p in shards(args.out)))
        for kind, dims in [('ordinary', 6), ('rm4d', 4)]:
            tick = time.perf_counter()
            groups = {}
            if kind == 'ordinary':
                keys = ordinary_keys(poses[ids], cfg)
            else:
                reduction = CheckedRM4D(cfg)
                keys = [reduction.get_indices_for_ee_pose(pose_matrix(p)) for p in poses[ids]]
            collect(groups, keys, ids, q, model.limits, cfg['representatives'])
            data = pack(groups, dims, cfg['representatives'])
            stats[kind] = dict(index_seconds=time.perf_counter()-tick, cells=len(groups),
                               array_bytes=sum(v.nbytes for v in data.values()))
            path = args.out / f'{kind}.npz'
            npz_write(path, **data, fingerprint=np.array(manifest['fingerprint']))
            stats[kind]['file_bytes'] = path.stat().st_size
            stats[kind]['total_build_seconds'] = stats['raw_sampling_seconds'] + stats[kind]['index_seconds']
            if kind == 'rm4d':
                stats[kind]['upstream_dense_bool_bytes'] = reduction.map.nbytes
                stats[kind]['status'] = 'approximate_requires_IK_limit_and_collision_recheck'
        json_write(args.out / 'index_stats.json', stats)
        progress(args.out, dict(stage='index_complete', **stats))


def load_maps(out, cfg, model):
    manifest = init_run(out, cfg, model)
    raw = read_raw(out)
    maps = {}
    for kind in ('ordinary', 'rm4d'):
        with np.load(out / f'{kind}.npz', allow_pickle=False) as d:
            if str(d['fingerprint']) != manifest['fingerprint']:
                raise ValueError('Stale index')
            # Detect additional sampling after indexing, including rejected samples.
            stats = json.loads((out / 'index_stats.json').read_text())
            if stats['samples'] != len(raw['q']):
                raise ValueError('Raw samples changed: run index again')
            maps[kind] = MapQuery(d, raw['q'], raw['pose'], cfg, kind, model)
    return raw, maps


def random_seeds(model, rng, count):
    return list(rng.uniform(*model.limits.T, size=(count, 6)))


def query(args, cfg, model):
    _, maps = load_maps(args.out, cfg, model)
    target = pose_matrix(args.pose)
    if args.transforms:
        d = json.loads(args.transforms.read_text())
        # Column-vector transforms: base_T_flange = inv(world_T_base) world_T_camera inv(flange_T_camera).
        target = np.linalg.inv(pose_matrix(d['world_T_base'])) @ target @ np.linalg.inv(pose_matrix(d['flange_T_camera']))
    result = dict(target_base_T_flange=as_pose(target).tolist(),
                  geometric_exclusion=model.exclusion(target), candidates={})
    for kind, m in maps.items():
        seeds = m.seeds(target, count=4)
        result['candidates'][kind] = dict(grid_hit=m.hit(target), seeds=[q.tolist() for q in seeds],
                                         interpretation='coarse_candidate' if m.hit(target) else 'unknown_no_cell')
        if args.refine:
            result['candidates'][kind]['refinement'] = model.ik(
                target, seeds + random_seeds(model, np.random.default_rng(args.test_seed), args.trials))
    path = args.out / 'last_query.json'
    json_write(path, result)
    print(json.dumps(result, ensure_ascii=False, indent=2))


def evaluate(args, cfg, model):
    _, maps = load_maps(args.out, cfg, model)
    rng = np.random.default_rng(args.test_seed)
    # n known positives, n SE(3) targets, n outer-bound and n orientation-bound negatives.
    targets = []
    while len(targets) < args.tests:
        q = rng.uniform(*model.limits.T)
        group = len(targets) % 3
        if group == 1:
            q[0] = rng.choice([-1, 1]) * (model.limits[0, 1] - rng.uniform(0, 0.005))
        elif group == 2:
            q[4] = rng.uniform(-1e-4, 1e-4)
        if model.valid(q):
            targets.append((model.fk(q), 'heldout_fk_' + ['general', 'joint1_boundary', 'wrist_singular'][group], q))
    for _ in range(args.tests):
        p = rng.uniform([-0.65, -0.65, -0.4], [0.65, 0.65, 0.9])
        t = np.eye(4)
        t[:3, :3] = Rotation.random(random_state=rng).as_matrix()
        t[:3, 3] = p
        targets.append((t, 'independent_se3', None))
    for _ in range(args.tests):
        direction = rng.normal(size=3)
        p = model.bound_center + direction/np.linalg.norm(direction) * rng.uniform(0.7, 0.9)
        t = np.eye(4)
        t[:3, :3] = Rotation.random(random_state=rng).as_matrix()
        t[:3, 3] = p
        targets.append((t, 'outer_bound_negative', None))
    added = 0
    while added < args.tests:
        direction = rng.normal(size=3)
        direction /= np.linalg.norm(direction)
        t = np.eye(4)
        t[:3, :3] = Rotation.random(random_state=rng).as_matrix()
        wrist = model.bound_center + direction*(model.wrist_center_radius + rng.uniform(.003, .03))
        t[:3, 3] = wrist + t[:3, 2]*model.wrist_axial
        if (np.linalg.norm(t[:3, 3]-model.bound_center) < model.bound_radius and
                model.exclusion(t) == 'outside_orientation_conditioned_wrist_sphere'):
            targets.append((t, 'orientation_boundary_negative', None))
            added += 1
    records = []
    print(f'Evaluating {len(targets)} independent targets; fixed multi-start budget for both maps.', flush=True)
    for i, (target, source, witness) in enumerate(targets):
        exclusion = model.exclusion(target)
        proven_negative = exclusion is not None
        entry = dict(id=i, source=source, pose=as_pose(target).tolist(),
                     heldout_witness=None if witness is None else witness.tolist(),
                     geometric_exclusion=exclusion, maps={})
        common_random = random_seeds(model, np.random.default_rng(np.random.SeedSequence([args.test_seed, i, 91])), args.trials)
        for kind, m in maps.items():
            # Query lookup timing excludes seed extraction, model loads and numerical IK.
            elapsed = []
            for _ in range(20):
                tick = time.perf_counter_ns()
                hit = m.hit(target)
                elapsed.append(time.perf_counter_ns()-tick)
            tick = time.perf_counter()
            seeds = m.seeds(target, 4)
            seed_seconds = time.perf_counter()-tick
            tick = time.perf_counter()
            refinement = (dict(status=exclusion, solution=None, attempts=[]) if proven_negative
                          else model.ik(target, seeds + common_random))
            entry['maps'][kind] = dict(hit=hit, query_median_ns=float(np.median(elapsed)),
                                       seed_seconds=seed_seconds, refinement_seconds=time.perf_counter()-tick,
                                       refinement=refinement)
        success = any(m['refinement']['solution'] is not None for m in entry['maps'].values())
        entry['reference'] = ('positive_fk_witness' if witness is not None else
                              'negative_geometric_proof' if proven_negative else
                              'positive_ik_witness' if success else 'unresolved')
        records.append(entry)
        if (i+1) % 10 == 0:
            print(f'  {i+1}/{len(targets)} targets', flush=True)
    summary = dict(test_seed=args.test_seed, targets=len(records), heldout_fk=args.tests,
                   random_se3=args.tests, outer_bound=args.tests, random_ik_starts=args.trials,
                   orientation_boundary_negative=args.tests,
                   map_ik_starts=4, max_nfev_per_start=160, position_tolerance_m=0.001,
                   angle_tolerance_rad=float(np.deg2rad(0.5)),
                   warning='IK failure is unknown, never negative ground truth; no trajectory/environment check', maps={})
    for kind in maps:
        positive = [r for r in records if r['reference'].startswith('positive')]
        negative = [r for r in records if r['reference'].startswith('negative')]
        unresolved = [r for r in records if r['reference'] == 'unresolved']
        tp = sum(r['maps'][kind]['hit'] for r in positive)
        fp = sum(r['maps'][kind]['hit'] for r in negative)
        hits = [r for r in records if r['maps'][kind]['hit']]
        summary['maps'][kind] = dict(known_positive=len(positive), proven_negative=len(negative),
            unresolved=len(unresolved), tp=tp, fn=len(positive)-tp, fp=fp, tn=len(negative)-fp,
            false_negative_rate=(len(positive)-tp)/len(positive) if positive else None,
            false_positive_rate=fp/len(negative) if negative else None,
            positive_predictive_value_on_resolved=tp/(tp+fp) if tp+fp else None,
            unresolved_hits=sum(r['maps'][kind]['hit'] for r in unresolved),
            hits=len(hits), hit_refined=sum(r['maps'][kind]['refinement']['solution'] is not None for r in hits),
            median_query_us=float(np.median([r['maps'][kind]['query_median_ns'] for r in records]))/1000,
            median_seed_ms=float(np.median([r['maps'][kind]['seed_seconds'] for r in records]))*1000,
            total_refinement_seconds=sum(r['maps'][kind]['refinement_seconds'] for r in records),
            heldout_ik_success=sum(r['maps'][kind]['refinement']['solution'] is not None
                                   for r in records if r['heldout_witness'] is not None))
        summary['maps'][kind]['by_source'] = {
            source: dict(targets=sum(r['source'] == source for r in records),
                         hits=sum(r['maps'][kind]['hit'] for r in records if r['source'] == source),
                         unresolved=sum(r['reference'] == 'unresolved' for r in records if r['source'] == source))
            for source in sorted({r['source'] for r in records})}
    json_write(args.out / 'evaluation.json', dict(summary=summary, records=records))
    print(json.dumps(summary, indent=2))


def visualize(args, cfg, model):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    raw, maps = load_maps(args.out, cfg, model)
    valid = (raw['collision_mask'] == 0) & raw['within_limits']
    poses = raw['pose'][valid]
    poses = poses[np.linspace(0, len(poses)-1, min(len(poses), 6000), dtype=int)]
    fig = plt.figure(figsize=(13, 10))
    ax = fig.add_subplot(221, projection='3d')
    color = Rotation.from_quat(poses[:, 3:]).as_matrix()[:, 2, 2]
    ax.scatter(*poses[:, :3].T, s=2, c=color, cmap='viridis')
    selected = poses[::max(1, len(poses)//60)]
    zaxes = Rotation.from_quat(selected[:, 3:]).as_matrix()[:, :, 2]
    ax.quiver(*selected[:, :3].T, *zaxes.T, length=0.05, color='black', alpha=0.5)
    ax.set(xlabel='base x [m]', ylabel='base y [m]', zlabel='base z [m]', title='Valid flange samples + flange z axes')
    ax = fig.add_subplot(222)
    ax.scatter(poses[:, 0], poses[:, 2], c=color, s=2, cmap='viridis')
    ax.set(xlabel='base x [m]', ylabel='base z [m]', title='Position projection (orientation aggregated)')
    ax.axis('equal')
    ax = fig.add_subplot(223)
    rpy = Rotation.from_quat(poses[:, 3:]).as_euler('xyz', degrees=True)
    ax.scatter(rpy[:, 2], rpy[:, 1], c=rpy[:, 0], s=3, cmap='twilight')
    ax.set(xlabel='yaw [deg]', ylabel='pitch [deg]', title='Full orientation samples; color = roll')
    ax = fig.add_subplot(224)
    keys = np.array(list(maps['rm4d'].groups))
    ax.scatter(keys[:, 0]*cfg['voxel_m'] + cfg['z_limits'][0],
               (keys[:, 1]+0.5)*180/cfg['theta_bins'], s=2)
    ax.set(xlabel='flange z [m]', ylabel='theta [deg]', title='Approximate RM4D cells, canonical xy aggregated')
    fig.suptitle('RM65 standard Link6 / base frame / offline candidate maps')
    fig.tight_layout()
    fig.savefig(args.out / 'map.png', dpi=160)
    plt.close(fig)
    print(args.out / 'map.png')


def verify(args, cfg, model):
    manifest = init_run(args.out, cfg, model)
    checksums = json.loads((args.out / 'checksums.json').read_text())
    paths = shards(args.out)
    errors = []
    checked = 0
    for i, path in enumerate(paths):
        if path.name != f'samples-{i:06d}.npz' or digest(path) != checksums.get(path.name):
            errors.append(f'{path.name}: sequence/checksum')
        with np.load(path, allow_pickle=False) as d:
            if str(d['fingerprint']) != manifest['fingerprint']:
                errors.append(f'{path.name}: fingerprint')
            q, pose, masks, within = (d[k] for k in ('q', 'pose', 'collision_mask', 'within_limits'))
            if (q.ndim != 2 or q.shape[1] != 6 or pose.shape != (len(q), 7) or
                    masks.shape != (len(q),) or within.shape != (len(q),) or
                    not np.isfinite(q).all() or not np.isfinite(pose).all()):
                errors.append(f'{path.name}: shape/nonfinite')
                continue
            if not (args.out / 'replay.json').exists():
                if len(q) != cfg['chunk_size']:
                    errors.append(f'{path.name}: incomplete chunk')
            limits_ok = np.all((q >= model.limits[:, 0]) & (q <= model.limits[:, 1]), axis=1)
            if not np.array_equal(limits_ok, within):
                errors.append(f'{path.name}: limits')
            ids = np.arange(len(q)) if args.full else np.unique(np.linspace(0, len(q)-1, min(10, len(q)), dtype=int))
            for j in ids:
                t = pose_matrix(pose[j])
                actual = model.fk(q[j])
                if not np.allclose(t, actual, atol=1e-10) or model.collision_mask(q[j]) != masks[j]:
                    errors.append(f'{path.name}/{j}: FK/collision')
                checked += 1
    result = dict(shards=len(paths), checked_rows=checked, full=args.full, errors=errors, passed=not errors)
    if not paths:
        raise ValueError('No completed shards')
    json_write(args.out / 'verification.json', result)
    print(json.dumps(result, indent=2))
    if errors:
        raise ValueError('Verification failed')


def replay(args, cfg, model):
    if args.source.resolve() == args.out.resolve() or args.out.exists():
        raise ValueError('Replay requires a NEW output directory')
    source_manifest = json.loads((args.source / 'manifest.json').read_text())
    source_checksums = json.loads((args.source / 'checksums.json').read_text())
    with locked(args.out):
        manifest = init_run(args.out, cfg, model)
        checksums = {}
        for path in shards(args.source):
            if digest(path) != source_checksums[path.name]:
                raise ValueError(f'Corrupt source: {path}')
            tick = time.perf_counter()
            with np.load(path, allow_pickle=False) as d:
                if str(d['fingerprint']) != source_manifest['fingerprint']:
                    raise ValueError('Source fingerprint mismatch')
                q = d['q']
            frames = [model.frames(row) for row in q]
            poses = np.array([as_pose(f[-1]) for f in frames])
            masks = np.array([model.collision_mask(row, f) for row, f in zip(q, frames)], dtype=np.uint32)
            within = np.all((q >= model.limits[:, 0]) & (q <= model.limits[:, 1]), axis=1)
            dest = args.out / path.name
            npz_write(dest, q=q, pose=poses, collision_mask=masks, within_limits=within,
                      fingerprint=np.array(manifest['fingerprint']), chunk_seconds=np.array(time.perf_counter()-tick))
            checksums[dest.name] = digest(dest)
        json_write(args.out / 'checksums.json', checksums)
        json_write(args.out / 'replay.json', dict(source=str(args.source.resolve()),
                   source_manifest=source_manifest, note='Original q retained even when outside new limits. '
                   'Expanded ranges require NEW sampling; replay cannot add missing coverage.'))
    print('Replay complete; run verify and index. Do not append uniform samples to a replay dataset.')


def inspect(args, cfg, model):
    result = metadata(cfg, model)
    result['geometry'] = model.joint_description
    result['zero_axes_in_base'] = [f[:3, 2].tolist() for f in model.frames(np.zeros(6))[1:]]
    result['rm4d_assumptions'] = dict(conclusion='requires_adjustment_approximate_only',
        base_axis_z_and_on_origin=True, wrist_axis_is_flange_z=True,
        joint1_span_rad=float(np.ptp(model.limits[0])), joint1_full_turn=bool(np.ptp(model.limits[0]) >= 2*np.pi),
        joint6_span_rad=float(np.ptp(model.limits[-1])), joint6_full_turn=bool(np.ptp(model.limits[-1]) >= 2*np.pi),
        collision_rotation_symmetry='not assumed: triangle meshes/base are not certified axisymmetric',
        query='Transform target into base frame; generic body tilt must be enumerated externally',
        changes='No geometry or limits changed; checked bounds/acos/poles; no ground plane; Link6 origin FK')
    result['zero_pose'] = as_pose(model.fk(np.zeros(6))).tolist()
    result['position_outer_bound'] = dict(center=model.bound_center.tolist(), radius=model.bound_radius,
                                        wrist_center_radius=model.wrist_center_radius,
                                        wrist_axial=model.wrist_axial, wrist_lateral=model.wrist_lateral)
    if args.save:
        json_write(args.save, result)
    print(json.dumps(result, ensure_ascii=False, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=HERE / 'config/smoke.json')
    parser.add_argument('--out', type=Path, default=ROOT / 'data/reachability/unified-model-smoke-20261115')
    sub = parser.add_subparsers(dest='command', required=True)
    p = sub.add_parser('inspect'); p.add_argument('--save', type=Path)
    p = sub.add_parser('sample'); p.add_argument('--samples', type=int)
    sub.add_parser('index')
    p = sub.add_parser('query')
    p.add_argument('--pose', type=float, nargs=7, required=True, metavar=('X', 'Y', 'Z', 'QX', 'QY', 'QZ', 'QW'))
    p.add_argument('--transforms', type=Path)
    p.add_argument('--refine', action='store_true')
    p.add_argument('--trials', type=int, default=8)
    p.add_argument('--test-seed', type=int, default=91065)
    p = sub.add_parser('evaluate')
    p.add_argument('--tests', type=int, default=30)
    p.add_argument('--trials', type=int, default=8)
    p.add_argument('--test-seed', type=int, default=91065)
    sub.add_parser('visualize')
    p = sub.add_parser('verify'); p.add_argument('--full', action='store_true')
    p = sub.add_parser('replay'); p.add_argument('--source', type=Path, required=True)
    args = parser.parse_args()
    cfg = load_config(args.config)
    model = RM65Model(cfg)
    if args.command == 'sample' and (args.out / 'replay.json').exists():
        raise ValueError('Do not mix replay and new uniform samples')
    if args.command == 'evaluate' and (args.tests <= 0 or args.trials < 0):
        raise ValueError('Invalid evaluation budget')
    globals()[args.command](args, cfg, model)


if __name__ == '__main__':
    main()
