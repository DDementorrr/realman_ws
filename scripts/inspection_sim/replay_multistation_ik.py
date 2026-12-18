#!/usr/bin/env python3
"""冻结多站 IK 上下文，使用正确模型的 MoveIt-only 做相同请求名额和全量初值诊断。"""
import argparse
from collections import Counter, defaultdict
import hashlib
import itertools
import json
import os
from pathlib import Path

from summarize_multistation_ik import real, requests


ROOT = Path(__file__).resolve().parents[2]
RUNS = ((3103, 'old'), (3103, 'new'), (3104, 'new'), (3104, 'old'))
CONTEXT = ('tcp_target_pose', 'current_q', 'station_xy_yaw', 'base_height_m', 'degradation_stage',
           'marker_world', 'intrinsics', 'image_shape', 'model_sha256', 'collision_map_sha256',
           'timeout_s', 'ik_group', 'ik_link', 'frame', 'avoid_collisions')
MAPS = dict(old=ROOT/'data/reachability/mobile-rm65-20261118',
            new=ROOT/'data/reachability/mobile-rm65-1p5m-20261120')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def fingerprint(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()).hexdigest()


def select(args):
    used = set()
    result, layers = [], []
    for case, map_name in RUNS:
        folder = args.experiment/f'full-{case}-{map_name}'/'run'
        scene = (args.prep/f'domains3-seed{case}'/'scene'/'collision_map.json').resolve()
        scene_hash = digest(scene)
        hand_eye_file = folder/'hand_eye.json'
        hand_eye = json.loads(hand_eye_file.read_text())['Link6_from_camera_optical'] if hand_eye_file.exists() else None
        summary = folder/'summary.json'
        model_hash = (json.loads(summary.read_text()).get('experiment_metadata', {}).get('robot_model_sha256')
                      if summary.is_file() else None)
        groups = defaultdict(list)
        for row in requests(folder):
            if real(row):
                groups[row['view_candidate_id']].append(row)
        eligible = defaultdict(list)
        excluded = Counter()
        for candidate, rows in groups.items():
            row = rows[0]
            phase = 'pre_departure' if candidate.startswith('multistation_plan:') else 'after_arrival'
            outcome = 'path_passed' if any(r.get('path_valid') is True for r in rows) else 'no_path_pass'
            layer = (phase, outcome)
            if (not hand_eye or not model_hash or any(row.get(key) is None for key in CONTEXT)
                    or row['collision_map_sha256'] != scene_hash or row['model_sha256'] != model_hash
                    or any(any(row[key] != other.get(key) for key in CONTEXT) for other in rows[1:])):
                excluded[layer] += 1
                continue
            context = {key: row[key] for key in CONTEXT}
            context['hand_eye'] = hand_eye
            key = fingerprint(context)
            priority = hashlib.sha256(f'20261203:{key}'.encode()).hexdigest()
            sample = dict(fingerprint=key, context=context, scene_file=str(scene), online_candidate=candidate,
                          online_run=str(folder), scene_seed=case, online_map=map_name,
                          phase=phase, online_outcome=outcome, station=row['station'], marker_id=row['marker_id'])
            eligible[layer].append((priority, sample))
        for layer in itertools.product(('pre_departure', 'after_arrival'), ('path_passed', 'no_path_pass')):
            pool = eligible[layer]
            taken = 0
            for _, sample in sorted(pool, key=lambda item: item[0]):
                if sample['fingerprint'] in used:
                    continue
                result.append(sample)
                used.add(sample['fingerprint'])
                taken += 1
                if taken == 3:
                    break
            layers.append(dict(scene_seed=case, online_map=map_name, phase=layer[0], online_outcome=layer[1],
                               eligible=len(pool), excluded_context=excluded[layer], selected=taken))
    value = dict(samples=result, sample_count=len(result), layers=layers, max_real_calls=20*len(result))
    with args.output.open('x') as stream:
        json.dump(value, stream, indent=2)
        stream.write('\n')
    print(f"frozen {len(result)} samples, at most {value['max_real_calls']} requests in two batches")


def run(args):
    if os.environ.get('REALMAN_ENV_PROFILE') != 'simulation' or os.environ.get('ROS_DOMAIN_ID') != '86':
        raise RuntimeError('MoveIt-only simulation profile/domain 86 required')
    import numpy as np
    import rclpy
    from inspection_core.view_search import view_joint_metrics
    from mobile_geometry import CollisionMap, base_tf
    from replay_ordering_decision_requests import Replay
    from simulation_profile import VIEW_JOINT_GATES, VIEW_SEARCH
    from run_inspection import Inspection, LIMITS, errors, plain
    from run_mobile_inspection import MobileInspection
    from replay_logged_candidate_targets import load_map
    from model import RM65Model

    class MatchedReplay(Replay):
        # 同一请求构造、timeout、FK、状态验证和场景应用，不发轨迹。
        until = Inspection.until
        reset_stats = Inspection.reset_stats
        ik_online = Inspection.ik
        seeds = Inspection.seeds
        normalize_seed = MobileInspection.normalize_seed
        sync_scene = MobileInspection.sync_scene
        valid = Inspection.valid

        def call(self, client, request, timeout=10.):
            return Inspection.call(self, self.clients[client] if isinstance(client, str) else client, request, timeout)

    cfg = json.loads((ROOT/'config/reachability/controller_rm65_1p5m.json').read_text())
    maps = {label: (json.loads((path/'manifest.json').read_text())['fingerprint'], path)
            for label, path in MAPS.items()}
    frozen = json.loads(args.samples.read_text())
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    replay = None
    try:
        replay = MatchedReplay()
        replay.reset_stats()
        replay.base = None
        replay.mode = 'map_mobile'
        replay.model = RM65Model(cfg)
        queries = {label: load_map(path, cfg, replay.model) for label, (_, path) in maps.items()}
        settings = dict(batch=args.batch, model_sha256=replay.model_sha256, samples_sha256=digest(args.samples),
                        fingerprints={label: value[0] for label, value in maps.items()},
                        maps={label: str(value[1]) for label, value in maps.items()},
                        path_checks='not evaluated; no arm execution', max_map_seeds=4)
        settings['view_search'] = VIEW_SEARCH
        (args.output/'session.json').write_text(json.dumps(settings, indent=2)+'\n')
        order = list(enumerate(frozen['samples']))
        if args.batch == 2:
            order.reverse()
        with (args.output/'results.jsonl').open('x') as stream:
            for index, sample in order:
                ctx = sample['context']
                scene = Path(sample['scene_file'])
                if (digest(scene) != ctx['collision_map_sha256'] or fingerprint(ctx) != sample['fingerprint']
                        or replay.model_sha256 != ctx['model_sha256']
                        or (ctx['ik_group'], ctx['ik_link'], ctx['frame'], ctx['avoid_collisions'], ctx['timeout_s'])
                        != ('rm_group', 'Link6', 'base_link', True, .03)):
                    raise RuntimeError(f"cannot reproduce context for {sample['fingerprint']}")
                replay.world = CollisionMap(json.loads(scene.read_text())['boxes'], .15)
                site = np.array(ctx['station_xy_yaw'])
                height = ctx['base_height_m']
                replay.sync_scene(site, height)
                target = np.array(ctx['tcp_target_pose'])
                current = np.array(ctx['current_q'])
                hand_eye = np.array(ctx['hand_eye'])
                stage = ctx['degradation_stage']
                marker = np.array(ctx['marker_world'])
                intrinsics = np.array(ctx['intrinsics'])
                shape = tuple(ctx['image_shape'])
                common = {'current': replay.normalize_seed(current, current),
                          'zero': replay.normalize_seed(np.zeros(6), current)}
                offers = {}
                for label, query in queries.items():
                    replay.map = query
                    picked = replay.seeds(target, current)[:-2]
                    usable = [replay.normalize_seed(seed, current) for seed in picked]
                    offers[label] = dict(hit=bool(query.hit(target)), picked=len(picked),
                                         normalized=[seed for seed in usable if seed is not None])
                first, second = ('old', 'new') if index % 2 == 0 else ('new', 'old')
                ordered = [common['current']]
                for a, b in itertools.zip_longest(offers[first]['normalized'], offers[second]['normalized']):
                    ordered.extend([a, b])
                ordered.append(common['zero'])
                # 精确同一个请求只运行一次；各比较臂都引用这一行。
                unique = {tuple(seed): seed for seed in ordered if seed is not None}
                seeds = list(unique.values())
                if args.batch == 2:
                    seeds.reverse()
                observed = {}
                for seed in seeds:
                    sent = []
                    failure = None
                    try:
                        replay.ik_online(target, [seed], on_request=sent.append, timeout_s=ctx['timeout_s'])
                    except Exception as exc:
                        if not sent or not sent[0].get('transport_status'):
                            raise
                        failure = str(exc)
                    report = sent[0]
                    error_m, error_rad = errors(replay.model.fk(seed), target)
                    report.update(seed_fk_position_m=error_m, seed_fk_orientation_rad=error_rad,
                                  seed_distance_from_current_rad=float(np.linalg.norm(seed-current)),
                                  transport_error=failure, view_rejection=None, qualified=False)
                    if report['accepted']:
                        q = report['solution']
                        margin, dq, outside_gate = view_joint_metrics(
                            q, current, VIEW_JOINT_GATES[stage], joint_limits=LIMITS)
                        report.update(solution_joint_delta_rad=dq, solution_joint_margin=margin)
                        camera = base_tf(site, height) @ replay.fk(q) @ hand_eye
                        reason = ('view_degradation_limit' if outside_gate
                                  else replay.world.visible(marker, camera, intrinsics, shape))
                        report.update(view_rejection=reason, qualified=reason is None)
                    key = fingerprint(seed.tolist())
                    observed[tuple(seed)] = key
                    value = dict(type='request', sample=sample['fingerprint'], request=key, **report)
                    stream.write(json.dumps(value, default=plain)+'\n')
                    stream.flush()
                common_refs = {label: observed.get(tuple(seed)) if seed is not None else None
                               for label, seed in common.items()}
                for label, offer in offers.items():
                    offer['requests'] = [observed[tuple(seed)] for seed in offer.pop('normalized')]
                value = dict(type='sample', sample=sample['fingerprint'], common=common_refs, map_offers=offers,
                             real_rows=len(seeds), candidate=sample['online_candidate'])
                stream.write(json.dumps(value, default=plain)+'\n')
                stream.flush()
                print(f"batch {args.batch}: sample {index+1}/{len(order)}, {len(seeds)} unique requests", flush=True)
        (args.output/'stats.json').write_text(json.dumps(replay.stats, default=plain, indent=2)+'\n')
    finally:
        if replay is not None:
            replay.node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='mode', required=True)
    selection = commands.add_parser('select')
    selection.add_argument('experiment', type=Path)
    selection.add_argument('prep', type=Path)
    selection.add_argument('output', type=Path)
    replay = commands.add_parser('run')
    replay.add_argument('samples', type=Path)
    replay.add_argument('output', type=Path)
    replay.add_argument('--batch', required=True, type=int, choices=(1, 2))
    args = parser.parse_args()
    {'select': select, 'run': run}[args.mode](args)


if __name__ == '__main__':
    main()
