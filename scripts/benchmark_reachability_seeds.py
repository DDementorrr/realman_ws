#!/usr/bin/env python3
"""Compare equal-start-budget IK seed strategies on fresh known-reachable FK targets."""
import argparse
import csv
import json
import sys
import time
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts/reachability'))
from model import RM65Model
from maps import MapQuery
from run import load_config, read_raw

def main():
    p = argparse.ArgumentParser()
    p.add_argument('--config', type=Path, default=ROOT/'scripts/reachability/config/offline.json')
    p.add_argument('--out', type=Path, default=ROOT/'data/reachability/offline-rm65b-standard')
    p.add_argument('--results', type=Path, default=ROOT/'data/reachability/offline-rm65b-standard/seed-benchmark')
    p.add_argument('--targets', type=int, default=30)
    p.add_argument('--seed', type=int, default=87065)
    args = p.parse_args()
    cfg = load_config(args.config)
    model = RM65Model(cfg)
    raw = read_raw(args.out)
    maps = {}
    for kind in ('ordinary', 'rm4d'):
        with np.load(args.out/f'{kind}.npz', allow_pickle=False) as d:
            maps[kind] = MapQuery(d, raw['q'], raw['pose'], cfg, kind, model)
    rng = np.random.default_rng(args.seed)
    # Targets come from a disjoint RNG stream and are never read from the map shards.
    witnesses = []
    while len(witnesses) < args.targets:
        q = rng.uniform(*model.limits.T)
        if model.valid(q):
            witnesses.append(q)
    target_matrices = [model.fk(q) for q in witnesses]
    targets = np.array([np.r_[t[:3, 3], Rotation.from_matrix(t[:3, :3]).as_quat()]
                        for t in target_matrices])
    random_starts = [rng.uniform(*model.limits.T, size=(24, 6)) for _ in targets]
    midpoint = model.limits.mean(axis=1)
    records = []
    modes = ('single_midpoint', 'random_single', 'random_24', 'ordinary_4_plus_20', 'rm4d_4_plus_20')
    for i, target_pose in enumerate(targets):
        target = np.eye(4)
        target[:3, :3] = Rotation.from_quat(target_pose[3:]).as_matrix()
        target[:3, 3] = target_pose[:3]
        candidate_cache, candidate_ms = {}, {}
        for kind, reach_map in maps.items():
            lookup_start = time.perf_counter()
            candidate_cache[kind] = reach_map.seeds(target, 4)
            candidate_ms[kind] = (time.perf_counter()-lookup_start)*1000
        def map_budget(kind):
            chosen = candidate_cache[kind][:4]
            return chosen + list(random_starts[i][:24-len(chosen)])
        mode_seeds = {
            'single_midpoint': [midpoint],
            'random_single': [random_starts[i][0]],
            'random_24': list(random_starts[i]),
            'ordinary_4_plus_20': map_budget('ordinary'),
            'rm4d_4_plus_20': map_budget('rm4d'),
        }
        for mode in modes:
            lookup_cost = candidate_ms['ordinary'] if mode == 'ordinary_4_plus_20' else (
                candidate_ms['rm4d'] if mode == 'rm4d_4_plus_20' else 0.0)
            t0 = time.perf_counter()
            result = model.ik(target, mode_seeds[mode])
            elapsed = time.perf_counter()-t0
            solution = result['solution']
            records.append(dict(target_id=i, mode=mode, success=solution is not None,
                attempts=len(result['attempts']), elapsed_ms=elapsed*1000,
                map_lookup_ms=lookup_cost, total_ms=elapsed*1000+lookup_cost,
                map_candidates=len(candidate_cache['ordinary'] if mode == 'ordinary_4_plus_20' else
                                   candidate_cache['rm4d']) if mode in ('ordinary_4_plus_20','rm4d_4_plus_20') else 0,
                position_error_m=None if solution is None else solution['position_error_m'],
                angle_error_rad=None if solution is None else solution['angle_error_rad'],
                solution_q_rad=None if solution is None else solution['q'],
                target_pose_xyzw=target_pose.tolist(),
                witness_q_rad=witnesses[i].tolist()))
        if (i+1) % 10 == 0:
            print(f'{i+1}/{args.targets}', flush=True)
    args.results.mkdir(parents=True, exist_ok=True)
    with (args.results/'per_target.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=records[0].keys()); writer.writeheader(); writer.writerows(records)
    summary = {}
    for mode in modes:
        rows = [r for r in records if r['mode'] == mode]
        times = [r['elapsed_ms'] for r in rows]
        total_times = [r['total_ms'] for r in rows]
        summary[mode] = dict(targets=len(rows), success=sum(r['success'] for r in rows),
            success_rate=sum(r['success'] for r in rows)/len(rows),
            mean_ik_calls=float(np.mean([r['attempts'] for r in rows])),
            p50_ms=float(np.percentile(times, 50)), p95_ms=float(np.percentile(times, 95)),
            total_p50_ms=float(np.percentile(total_times, 50)),
            total_p95_ms=float(np.percentile(total_times, 95)),
            mean_map_candidates=float(np.mean([r['map_candidates'] for r in rows])),
            no_collision_solutions=sum(r['success'] for r in rows))
    (args.results/'summary.json').write_text(json.dumps(dict(seed=args.seed,targets=args.targets,
        test=f'fresh collision-free FK targets from seed {args.seed}; witness q used only for scoring and excluded from solver seeds',
        max_nfev_per_start=160,tolerances=dict(position_m=.001,angle_deg=.5),
        collision='all 15 nonadjacent mesh pairs',strategies=summary), indent=2)+'\n')
    fig, ax = plt.subplots(figsize=(9, 4.5))
    ax.boxplot([[r['total_ms'] for r in records if r['mode']==m] for m in modes], labels=modes,
               showfliers=False)
    ax.set_ylabel('Map query + numerical IK per target [ms]'); ax.tick_params(axis='x', rotation=20); ax.grid(axis='y', alpha=.25)
    fig.tight_layout(); fig.savefig(args.results/'ik_time.png', dpi=160); plt.close(fig)
    print(json.dumps(summary, indent=2))

if __name__ == '__main__': main()
