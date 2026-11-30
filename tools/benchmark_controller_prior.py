#!/usr/bin/env python3
"""Plan-only controller model comparison, isolated domain 88. Never executes."""
import argparse
import json
import os
from pathlib import Path
import sys
import time
import numpy as np
import yaml
import rclpy
from moveit_msgs.srv import GetMotionPlan, GetPositionIK

MAIN = Path(__file__).resolve().parents[1]
HW = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(MAIN/'scripts'), str(MAIN/'scripts/reachability')]
from benchmark_inspection_map_moveit import Bench, MODES, joint_goal
from run import load_config, read_raw, metadata
from model import RM65Model, as_pose, digest
from maps import MapQuery


class ControllerBench(Bench):
    def __init__(self, args):
        self.args = args
        if os.environ.get('ROS_DOMAIN_ID') != '88':
            raise RuntimeError('Only isolated ROS_DOMAIN_ID=88 allowed')
        self.cfg = load_config(args.config)
        self.model = RM65Model(self.cfg)
        manifest = json.loads((args.data/'manifest.json').read_text())
        if metadata(self.cfg, self.model)['fingerprint'] != manifest['fingerprint']:
            raise RuntimeError('Map/model provenance mismatch')
        tick = time.perf_counter()
        raw = read_raw(args.data)
        self.maps = {}
        for kind in ('ordinary', 'rm4d'):
            with np.load(args.data/f'{kind}.npz', allow_pickle=False) as data:
                self.maps[kind] = MapQuery(data, raw['q'], raw['pose'], self.cfg, kind, self.model)
        self.load_seconds = time.perf_counter()-tick
        self.node = rclpy.create_node('controller_prior_plan_only')
        self.plan_client = self.node.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.ik_client = self.node.create_client(GetPositionIK, '/compute_ik')
        for client in (self.plan_client, self.ik_client):
            if not client.wait_for_service(timeout_sec=20):
                raise RuntimeError(f'Missing service {client.srv_name}')
        if any(n in ('rm_driver', 'rm_control') for n, _ in self.node.get_node_names_and_namespaces()):
            raise RuntimeError('Hardware-facing node in isolated domain')
        self.obstacle = None
        self.rows, self.trajectories = [], []

    def execute(self, *args, **kwargs):
        raise RuntimeError('Physical and simulated execution unavailable in this tool')

    def trial(self, case, mode, repeat, execution=False):
        if mode != 'current_then_rm4d_kdl':
            super().trial(case, mode, repeat, execution)
            row = self.rows[-1]
            row['map_queries'] = int(mode.endswith('_prior_kdl'))
            row['candidate_targets_evaluated'] = 1
            self.save()
            return
        # Same current-state first attempt, then query only if it does not yield
        # a validated path. Map misses still preserve deterministic IK fallback.
        start, target = np.array(case['start_q_rad']), np.array(case['target_matrix'])
        tick = time.perf_counter()
        seeds = [start]
        used_map = False
        row = dict(case_id=case['id'], source=case['source'], mode=mode, repeat=repeat,
            execution_trial=False, map_hit=None, map_queries=0, map_candidates=0, map_ms=0.,
            ik_calls=0, ik_ms=0., planning_calls=0, planning_ms=0., validation_ms=0.,
            path_pass=False, endpoint_pass=False, execution_pass=None, execution_ms=None,
            reason='unresolved_budget', candidate_targets_evaluated=1)
        while seeds and row['ik_calls'] < 6 and time.perf_counter()-tick < self.args.budget-.01:
            seed = seeds.pop(0)
            phase = time.perf_counter(); q = self.kdl(target, seed)
            row['ik_calls'] += 1; row['ik_ms'] += (time.perf_counter()-phase)*1000
            if q is not None:
                row['endpoint_pass'] = True
                phase = time.perf_counter()
                response = self.plan(start, joint_goal(q), self.args.budget-(time.perf_counter()-tick))
                row['planning_calls'] += 1; row['planning_ms'] += (time.perf_counter()-phase)*1000
                if response is not None and response.motion_plan_response.error_code.val == 1:
                    trajectory = response.motion_plan_response.trajectory
                    phase = time.perf_counter(); audit = self.audit(trajectory, start, target)
                    row['validation_ms'] += (time.perf_counter()-phase)*1000; row['audit'] = audit
                    if audit['passed']:
                        row['path_pass'] = True; row['reason'] = 'verified_sampled_path'
                        jt = trajectory.joint_trajectory
                        qs = np.array([[p.positions[jt.joint_names.index(n)] for n in self.model.metadata()['joint_names']]
                                       for p in jt.points])
                        row['joint_path_length_rad'] = float(np.linalg.norm(np.diff(qs, axis=0), axis=1).sum())
                        row['trajectory_duration_s'] = jt.points[-1].time_from_start.sec+jt.points[-1].time_from_start.nanosec*1e-9
                        self.trajectories.append(dict(case_id=case['id'], mode=mode, repeat=repeat,
                            joint_names=list(jt.joint_names), points=[dict(positions=list(p.positions),
                            time_s=p.time_from_start.sec+p.time_from_start.nanosec*1e-9) for p in jt.points]))
                        break
            if not used_map and time.perf_counter()-tick < self.args.budget-.01:
                phase = time.perf_counter(); used_map = True
                row['map_queries'] = 1; row['map_hit'] = self.maps['rm4d'].hit(target)
                candidates = self.map_seeds('rm4d', target)
                row['map_candidates'] = len(candidates)
                rng = np.random.default_rng(np.random.SeedSequence([9065, case['id'], repeat]))
                fallback = [np.zeros(6), *list(rng.uniform(*self.model.limits.T, size=(4, 6)))]
                seeds = candidates+fallback[:5-len(candidates)]
                row['map_ms'] += (time.perf_counter()-phase)*1000
        row['solve_ms'] = (time.perf_counter()-tick)*1000
        row['total_ms'] = row['solve_ms']; row['budget_overrun'] = row['solve_ms'] > self.args.budget*1000+50
        self.rows.append(row); self.save()
        print(f"case={case['id']} repeat={repeat} {mode} path={row['path_pass']} map_queries={row['map_queries']}", flush=True)

    def run(self):
        self.args.results.mkdir(parents=True, exist_ok=False)
        source = HW/'src/inspection_pkg/config/waypoints.yaml'
        content = yaml.safe_load(source.read_text())
        states = [('home', content['home'])]+[(p['name'], p['joints']) for p in content['waypoints']]
        cases = []
        for i, (sn, sq) in enumerate(states):
            for j, (tn, tq) in enumerate(states):
                if i == j:
                    continue
                if not self.model.valid(np.array(sq)) or not self.model.valid(np.array(tq)):
                    raise RuntimeError(f'Historical state not valid under controller model: {sn}, {tn}')
                t = self.model.fk(tq)
                cases.append(dict(id=len(cases), source=f'{sn} -> {tn}',
                                  start_q_rad=sq, target_matrix=t.tolist(), target_pose_xyzw=as_pose(t).tolist()))
        (self.args.results/'cases.json').write_text(json.dumps(dict(
            source=str(source), source_sha256=digest(source), cases=cases,
            warning='Historical joints converted into controller-model poses. No current visual targets or task replay.'),
            ensure_ascii=False, indent=2))
        ready = np.array([0, .5, -1, 0, .5, 0])
        self.kdl(self.model.fk(ready), np.zeros(6))
        self.plan(ready, joint_goal(ready), .2)
        modes = MODES+('current_then_rm4d_kdl',)
        for repeat in range(self.args.repeats):
            for case in cases:
                shift = (repeat+case['id']) % len(modes)
                for mode in modes[shift:]+modes[:shift]:
                    self.trial(case, mode, repeat)
        summary = {}
        for mode in modes:
            rows = [r for r in self.rows if r['mode'] == mode]
            summary[mode] = dict(trials=len(rows), path_pass=sum(r['path_pass'] for r in rows),
                solve_p50_ms=float(np.percentile([r['solve_ms'] for r in rows], 50)),
                solve_p95_ms=float(np.percentile([r['solve_ms'] for r in rows], 95)),
                mean_external_ik_calls=None if mode == 'native_pose' else float(np.mean([r['ik_calls'] for r in rows])),
                mean_map_candidates=float(np.mean([r['map_candidates'] for r in rows])),
                total_map_queries=sum(r['map_queries'] for r in rows),
                total_external_ik_calls=None if mode == 'native_pose' else sum(r['ik_calls'] for r in rows),
                mean_planning_calls=float(np.mean([r['planning_calls'] for r in rows])),
                mean_path_length_rad=float(np.mean([r['joint_path_length_rad'] for r in rows if r['path_pass']])),
                mean_trajectory_s=float(np.mean([r['trajectory_duration_s'] for r in rows if r['path_pass']])))
        result = dict(scope='controller-calibrated bare arm, empty scene, historical pose planning only',
            model_fingerprint=metadata(self.cfg, self.model)['fingerprint'], budget_s=self.args.budget,
            max_external_ik_calls=6, ik_timeout_s=.05, native_internal_ik_calls='unknown; not instrumented',
            position_tolerance_m=.001, rotation_tolerance_deg=.5, scaling=self.args.scaling,
            path_audit_step_rad=.02, map_load_seconds=self.load_seconds, summaries=summary,
            real_inspection_executed=False, current_camera_extrinsics_verified=False)
        (self.args.results/'summary.json').write_text(json.dumps(result, indent=2))
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(10, 4))
        ax.bar(range(len(summary)), [r['solve_p50_ms'] for r in summary.values()])
        ax.set_xticks(range(len(summary)), summary.keys(), rotation=20, ha='right')
        ax.set_ylabel('Planning + lookup + IK + audit median [ms]')
        fig.tight_layout(); fig.savefig(self.args.results/'comparison.png', dpi=150); plt.close(fig)
        print(json.dumps(result, indent=2))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', type=Path, default=HW/'config/reachability_rm65_controller_1p5m.json')
    p.add_argument('--data', type=Path, default=HW/'data/reachability/rm65-controller-1p5m-20261111')
    p.add_argument('--results', type=Path, required=True)
    p.add_argument('--repeats', type=int, default=3)
    p.add_argument('--budget', type=float, default=2.)
    p.add_argument('--scaling', type=float, default=.05)
    a = p.parse_args()
    if a.repeats < 1 or a.budget <= 0 or not 0 < a.scaling <= .05:
        p.error('positive repeats/budget and scaling (0,.05] required')
    a.execute_sim = False
    rclpy.init(); bench = None
    try:
        bench = ControllerBench(a); bench.run()
    finally:
        if bench is not None:
            bench.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
