#!/usr/bin/env python3
"""固定候选上复用在线 choose_view，真实检查前一构型至目标及回 Home 路径，不执行。"""
import argparse
from collections import defaultdict
import hashlib
import json
import os
from pathlib import Path
from types import SimpleNamespace

from replay_multistation_ik import MAPS, fingerprint


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('samples', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if os.environ.get('REALMAN_ENV_PROFILE') != 'simulation' or os.environ.get('ROS_DOMAIN_ID') != '86':
        raise RuntimeError('MoveIt-only simulation profile/domain required')
    import numpy as np
    import rclpy
    from mobile_geometry import base_tf, CollisionMap
    from replay_ordering_decision_requests import Replay
    from run_inspection import Inspection, ROOT, plain
    from replay_logged_candidate_targets import load_map
    from run_mobile_inspection import MobileInspection
    from model import RM65Model

    class PathReplay(Replay, MobileInspection):
        ik = Inspection.ik
        valid = Inspection.valid
        fk = Inspection.fk
        audit = Inspection.audit
        plan = Inspection.plan

        def call(self, client, request, timeout=10.):
            return Inspection.call(self, self.clients[client] if isinstance(client, str) else client, request, timeout)

    frozen = json.loads(args.samples.read_text())
    selected = {}
    for row in frozen['samples']:
        layer = tuple(row[k] for k in ('scene_seed','online_map','phase','online_outcome'))
        selected.setdefault(layer, row)
    args.output.mkdir(parents=True)
    (args.output/'sample_ids.json').write_text(json.dumps(list(selected.values()), indent=2)+'\n')
    rclpy.init()
    app = None
    try:
        app = PathReplay()
        app.out = args.output
        app.base = None
        app.mode = 'map_mobile'
        app.capture_candidate_pool = False
        app.map_seed_cache = None
        app.ik_solution_cache = {}
        app.args = SimpleNamespace(max_views=150, view_budget=12., planner_id=app.planner_id, speed_percent=40)
        app.reasons = defaultdict(int)
        cfg = json.loads((ROOT/'config/reachability/controller_rm65_1p5m.json').read_text())
        app.model = RM65Model(cfg)
        maps = {name:load_map(path,cfg,app.model) for name,path in MAPS.items()}
        app.optimization = json.loads((ROOT/'config/experiments/simulation/mobile_ik_baseline.json').read_text())
        input_runs = {}
        outcomes = []
        with (args.output/'results.jsonl').open('x') as output:
            for i, row in enumerate(selected.values()):
                context = row['context']
                source = Path(row['online_run'])/'ik_requests.jsonl'
                if source not in input_runs:
                    rows = {}
                    for line in source.read_text().splitlines():
                        entry = json.loads(line)
                        if entry.get('sent'):
                            rows.setdefault(entry['view_candidate_id'],entry)
                    input_runs[source] = rows
                entry = input_runs[source][row['online_candidate']]
                scene = Path(row['scene_file'])
                assert fingerprint(context) == row['fingerprint']
                assert hashlib.sha256(scene.read_bytes()).hexdigest() == context['collision_map_sha256']
                assert app.model_sha256 == context['model_sha256']
                app.robot_model_sha256 = app.model_sha256
                app.collision_map_sha256 = context['collision_map_sha256']
                app.world = CollisionMap(json.loads(scene.read_text())['boxes'], .15)
                site = np.asarray(context['station_xy_yaw'])
                height = context['base_height_m']
                current = np.asarray(context['current_q'])
                app.home = np.asarray(entry['home_q'])
                app.intrinsics = np.asarray(context['intrinsics'])
                app.shape = tuple(context['image_shape'])
                app.flange_camera = np.asarray(context['hand_eye'])
                app.camera_flange = np.linalg.inv(app.flange_camera)
                app.station = row['station']
                view = dict(tier=entry['view_tier'], degradation_stage=context['degradation_stage'],
                            camera=np.asarray(entry['camera_goal_world']), marker_world=np.asarray(context['marker_world']),
                            roll_deg=entry['camera_roll_deg'])
                tcp = np.linalg.inv(base_tf(site,height)) @ view['camera'] @ app.camera_flange
                np.testing.assert_allclose(tcp,context['tcp_target_pose'],atol=1e-12,rtol=0.)
                order = [('old',False),('old',True),('new',True),('new',False)]
                if i%2:
                    order.reverse()
                successful = {}
                for name, staged in order:
                    app.reset_stats()
                    app.stats['ik_candidates'] = 0
                    app.stats['ik_calls_by_stage'] = {}
                    app.stats['ik_ms_by_stage'] = {}
                    app.ik_records = []
                    app.map = maps[name]
                    app.staged_ik = staged
                    selected_view, trajectory = app.choose_view(row['marker_id'],[view],site,current,
                        stage='paired',current_height=height,fixed_height=True)
                    arm = None if trajectory is None else app.trajectory_q(trajectory)
                    value = dict(sample=row['fingerprint'], map=name, staged=staged, qualified=selected_view is not None,
                                 selected=selected_view, q_path=arm, requests=app.ik_records,
                                 path_wall_ms=app.stats['planning_ms'])
                    output.write(json.dumps(value,default=plain)+'\n')
                    output.flush()
                    successful[f'{name}-{"staged" if staged else "baseline"}'] = selected_view is not None
                outcomes.append(dict(sample=row['fingerprint'], **successful))
                print(f'fixed path {i+1}/{len(selected)} {successful}',flush=True)
        (args.output/'summary.json').write_text(json.dumps(dict(model_sha256=app.model_sha256,outcomes=outcomes),indent=2)+'\n')
    finally:
        if app is not None:
            app.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
