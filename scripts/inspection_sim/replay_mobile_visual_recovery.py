#!/usr/bin/env python3
"""在历史图像时刻的实测底盘/关节状态比较 A/B/C，只调用 MoveIt 服务。"""
import argparse
from collections import defaultdict
import hashlib
import json
import os
from pathlib import Path
import time
from types import SimpleNamespace

import numpy as np
import rclpy

from diagnose_mobile_visibility import origin_observations, read
from mobile_geometry import CollisionMap
from replay_ordering_decision_requests import Replay
from run_inspection import Inspection, ROOT, plain
from simulation_profile import SIM_ARRIVAL_TOLERANCES
from run_mobile_inspection import MobileInspection, transport_spheres
from replay_logged_candidate_targets import load_map
from model import RM65Model
from visual_recovery_geometry import alternate_centers, visibility


class PathReplay(Replay, MobileInspection):
    ik = Inspection.ik
    valid = Inspection.valid
    fk = Inspection.fk
    plan = Inspection.plan
    audit = Inspection.audit

    def call(self, client, request, timeout=10.):
        return Inspection.call(self, self.clients[client] if isinstance(client, str) else client,
                               request, timeout)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def inputs(run, rejected_path, mid):
    frame = read(rejected_path)
    execution = read(run/'multistation_execution.json')
    station = next(entry for entry in execution if mid in entry['target_order'])
    plan = read(run/'multistation_plan.json')['stations'][station['index']-1]
    latest = [event for line in (run/'events.jsonl').open() for event in (json.loads(line),)
              if (event['phase'] == 'multistation_arm_execution'
                  and event['label'].startswith(f'station{station["index"]}:')
                  and (event['label'].endswith(f'->probe_{mid}') if '_probe_' in rejected_path.name
                       else event['label'].endswith(f'->confirmed_{mid}')))]
    if not latest:
        raise ValueError('no measured pre-window arm endpoint')
    before_window = np.asarray(latest[0]['actual_q'])
    current = np.asarray(frame['q'])
    if np.max(np.abs(before_window - current)) > .008:
        raise ValueError('measured arm endpoint and image-time feedback disagree')
    world_from_base = np.asarray(frame['world_from_base_at_image'])
    actual = np.r_[world_from_base[:2, 3], np.arctan2(world_from_base[1, 0], world_from_base[0, 0]),
                   world_from_base[2, 3]]
    if np.any(np.abs(actual - station['actual_pose']) >= SIM_ARRIVAL_TOLERANCES):
        raise ValueError('image-time TF and measured station arrival disagree')
    camera = world_from_base @ np.asarray(frame['Tbc'])
    shape = frame.get('image_shape')
    if shape is None:
        depth = np.load(run/frame['files']['depth_raw'], mmap_mode='r', allow_pickle=False)
        shape = depth.shape
    # 用历史保存的原点观测冻结同一份输入；过去三个在线窗口的完整 PnP 包未知。
    observed = origin_observations(run)
    return frame, actual, current, camera, tuple(shape), plan, observed, before_window


def compare(app, run, saved, mid, scene):
    frame, actual, current, camera, app.shape, plan, observed, before_window = inputs(run, saved, mid)
    app.station = plan['index']
    app.base = actual
    app.world = CollisionMap(read(scene)['boxes'], actual[3])
    app.collision_map_sha256 = digest(scene)
    app.home = np.asarray(plan['transport_q'])
    app.world.spheres = list(transport_spheres(app.model, app.home))
    app.flange_camera = np.asarray(read(run/'hand_eye.json')['Link6_from_camera_optical'])
    app.camera_flange = np.linalg.inv(app.flange_camera)
    app.intrinsics = np.asarray(frame['K'])
    distortion = np.asarray(frame['D'])
    observed = {key: dict(value, marker_world=np.asarray(value['marker_world']),
                          camera_world=np.asarray(value['camera_world']))
                for key, value in observed.items()}
    app.reset_stats()
    app.sync_scene(actual[:3], actual[3])
    views = list(app.view_tiers(observed[mid]))
    context = dict(frame=str(saved), image_stamp_s=frame['stamp_s'], marker_id=mid,
                   input_scope='image-time robot state, same recorded origin PnP snapshot for A/B/C',
                   live_window_pnp_packets='not retained', before_window_q=before_window, image_q=current,
                   image_time_base=actual, world_from_base_at_image=frame['world_from_base_at_image'],
                   home_q=app.home, intrinsics=app.intrinsics, distortion=distortion,
                   camera_world=camera, scene_hash=app.collision_map_sha256,
                   observation_record_sha256={path.name:digest(path) for path in
                                              sorted(run.glob('origin_pnp_best_id*.json'))})
    results = [dict(policy='A_same_center', hold_state_valid=app.valid(current),
                    estimate=visibility(mid, observed, camera, app.intrinsics, distortion, app.shape),
                    raw_decoded=mid in {value['id'] for value in frame['aruco_detections']})]
    for policy in ('geometry', 'occlusion'):
        start = time.monotonic()
        candidates = alternate_centers(views, mid, observed, camera, app.intrinsics, distortion,
                                       app.shape, policy)
        row = dict(policy=policy, selection_wall_s=time.monotonic()-start, centers=[])
        results.append(row)
        for index, candidate in enumerate(candidates, 1):
            app.reset_stats()
            app.stats.update(ik_candidates=0, ik_calls_by_stage={}, ik_ms_by_stage={})
            app.ik_records = []
            tick = time.monotonic()
            selected, trajectory = app.choose_view(mid, candidate['views'], actual[:3], current,
                stage=f'fixed_{policy}_{index}', current_height=float(actual[3]), fixed_height=True)
            row['centers'].append(dict(center=candidate['center_world'], estimate=candidate['estimate'],
                path_accepted=trajectory is not None, selected=selected,
                q_path=None if trajectory is None else app.trajectory_q(trajectory),
                joint_travel_rad=None if selected is None else np.abs(
                    np.diff(selected['arm_outbound'], axis=0)).sum(),
                selected_projection=None if selected is None else visibility(
                    mid, observed, selected['camera_world'], app.intrinsics, distortion, app.shape),
                wall_s=time.monotonic()-tick, requests=app.ik_records))
    return dict(context=context, geometrically_valid_views=len(views), results=results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('historical_matrix', type=Path)
    parser.add_argument('scene_collision_map', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if (os.environ.get('REALMAN_ENV_PROFILE'), os.environ.get('ROS_DOMAIN_ID'),
            os.environ.get('ROS_LOCALHOST_ONLY')) != ('simulation', '86', '1'):
        raise RuntimeError('Requires localhost-only MoveIt simulation domain 86')
    args.output.mkdir()
    cfg = read(ROOT/'config/reachability/controller_rm65_1p5m.json')
    rclpy.init()
    app = None
    try:
        app = PathReplay()
        app.out = args.output
        app.mode = 'visual_recovery_replay'
        app.args = SimpleNamespace(max_views=150, view_budget=12., planner_id=app.planner_id, speed_percent=40)
        app.reasons = defaultdict(int)
        app.capture_candidate_pool = False
        app.map_seed_cache = None
        app.ik_solution_cache = {}
        app.optimization = read(ROOT/'config/experiments/simulation/mobile_ik_baseline.json')
        app.staged_ik = False
        app.map = load_map(ROOT/'data/reachability/mobile-rm65-20261118', cfg, RM65Model(cfg))
        app.model = app.map.model
        app.robot_model_sha256 = app.model_sha256
        for case, stem, mid in [('old-staged', 'id45_arrival_probe_rejected', 45),
                                ('new-base', 'id8_capture_rejected_1', 8),
                                ('new-staged', 'id8_capture_rejected_1', 8)]:
            run = args.historical_matrix/f'dev-3104-{case}'/'run'
            saved = run/f'{stem}.json'
            try:
                row = compare(app, run, saved, mid, args.scene_collision_map)
            except (KeyError, FileNotFoundError, StopIteration, ValueError) as exc:
                row = dict(pairable=False, frame=str(saved), reason=str(exc))
            (args.output/f'{case}.json').write_text(json.dumps(row, default=plain, indent=2)+'\n')
            print(f'{case} fixed comparison written', flush=True)
    finally:
        if app is not None:
            app.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
