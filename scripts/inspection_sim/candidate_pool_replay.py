"""仿真研究实验入口，使用冻结候选池重放站位提名、IK 消融和重复性检查。"""
import hashlib
import json
import random
import time
from collections import Counter
from pathlib import Path

import numpy as np

from candidate_pool import file_sha256, iter_json_array, pool_header, select_fixed_pool_candidates
from inspection_core.candidate_ranking import candidate_sort_key
from inspection_core.view_search import view_joint_metrics
from simulation_profile import VIEW_JOINT_GATES
from inspection_core.mobile_candidates import geometric_fallback_candidates
from mobile_geometry import base_tf, inverse_xy, path_cost, rot
from run_inspection import LIMITS, NAMES, errors


def _load_frozen_calibration(app, record_dir):
    """读取候选池记录对应的手眼变换、相机内参和深度图尺寸。"""
    hand_eye = json.loads((record_dir/'hand_eye.json').read_text())
    app.flange_camera = np.asarray(hand_eye['Link6_from_camera_optical'], dtype=float)
    app.camera_flange = np.linalg.inv(app.flange_camera)
    calibration = sorted(record_dir.glob('origin_pnp_best_id*.json'))[0]
    app.intrinsics = np.asarray(json.loads(calibration.read_text())['K'])
    import cv2
    app.shape = cv2.imread(str(calibration.with_name(calibration.stem + '_depth.png')),
                           cv2.IMREAD_UNCHANGED).shape[:2]


def replay_station_nominations(app, pool_path, selected_station, *, transport_spheres):
    """只改变站位提名，三组共用冻结 PnP、几何排序与固定非地图 Seed。"""
    tick = time.perf_counter()
    xy_by_source = {name: {} for name in ('old_map_inverse', 'new_map_inverse',
                                          'geometric_fallback')}
    raw = Counter()
    queries = Counter()
    # input_snapshot 是 generation_events 的首条记录。只读这一条，
    # 不再遍历约 1.68 GB 的其余候选和查询事件；从冻结 PnP 与地图索引
    # 重算逆查，恢复量化集合及各格的真实 XY 代表。
    snapshot = next(iter_json_array(pool_path, 'generation_events'), None)
    if snapshot is None:
        raise RuntimeError('station nomination replay is missing the frozen PnP snapshot')
    if snapshot.get('kind') != 'input_snapshot':
        raise RuntimeError('first frozen generation event is not input_snapshot')
    nomination_read_ms = (time.perf_counter()-tick)*1000
    from maps import CheckedRM4D
    proposal_maps = {'old_map_inverse': app.map.reduction}
    new_reduction = CheckedRM4D(app.map_config)
    with np.load(app.args.candidate_new_map/'rm4d.npz', allow_pickle=False) as index:
        new_keys = index['keys']
        if str(index['fingerprint']) != json.loads(
                (app.args.candidate_new_map/'manifest.json').read_text())['fingerprint']:
            raise RuntimeError('new map index fingerprint mismatch')
        if len(new_keys):
            new_reduction.map[tuple(new_keys.T)] = True
    proposal_maps['new_map_inverse'] = new_reduction
    query_started = time.perf_counter()
    for height in snapshot['heights']:
        for marker_id, views in sorted(snapshot['views'].items(), key=lambda item: int(item[0])):
            for view in app.roll_group_samples(views, 9):
                flange = np.asarray(view['camera']) @ app.camera_flange
                for source, reduction in proposal_maps.items():
                    points = inverse_xy(reduction, flange, float(height))
                    raw[source] += len(points)
                    queries[source] += 1
                    for point in points:
                        key = tuple(np.round(point/.05).astype(int))
                        # 与在线 sites() 的赋值语义一致：同一量化格的后续
                        # 原始提名覆盖此前代表点。
                        xy_by_source[source][key] = (np.asarray(point), source)
    markers = np.asarray(list(snapshot['markers'].values()))
    center = markers[:, :2, 3].mean(axis=0)
    normal = markers[:, :2, 2].mean(axis=0)
    normal /= np.linalg.norm(normal)
    tangent = rot(np.pi/2) @ normal
    # 回放继续逐个计入原始提名数，量化冲突时仍保留该来源的首个点。
    for key, point, _, _ in geometric_fallback_candidates(center, normal, tangent):
        xy_by_source['geometric_fallback'].setdefault(
            key, (point, 'geometric_fallback'))
        raw['geometric_fallback'] += 1
        queries['geometric_fallback'] += 1
    query_recompute_ms = (time.perf_counter()-query_started)*1000
    start = np.asarray(snapshot['start_pose'])
    transport_home = np.asarray(selected_station['transport_q_rad'])
    app.world.spheres = list(transport_spheres(app.model, transport_home))
    zero_home = transport_home.copy()
    zero_home[0] = 0.
    look = (app.model.fk(zero_home) @ app.flange_camera)[:2, 2]
    mounting_yaw = np.arctan2(look[1], look[0])
    old, new, geometric = xy_by_source.values()
    if app.args.candidate_unique_station_replay:
        shared_keys = old.keys() & new.keys()
        exclusive_keys = new.keys() - old.keys()
        cases = {
            'N-new-exclusive': {key: new[key] for key in exclusive_keys},
            'N-shared-control': {key: old[key] for key in shared_keys},
        }
    else:
        cases = {'N-old': old, 'N-new': new, 'N-new+geometry': geometric | new}
    all_selected = {}
    filters = {}
    for name, xy in cases.items():
        tick = time.perf_counter()
        app.event('replaying_station_nomination', source_group=name)
        prior_rejections = app.reasons.copy()
        sites = app.filter_station_xy(xy, start, markers, center, normal, tangent,
                                       zero_home, mounting_yaw)
        group_rejections = dict(app.reasons - prior_rejections)

        def station_key(row):
            site = row[0]
            cost = path_cost(np.array([start[:3], site]))
            return (cost['xy_m'] + .15*cost['yaw_rad'], *site)

        sites.sort(key=station_key)
        top_k = (5 if app.args.candidate_unique_station_replay
                 else app.args.candidate_pool_top_k)
        filter_ms = (time.perf_counter()-tick)*1000
        groups = all_selected[name] = {}
        station_rows = []
        valid_stations = []
        view_ms = 0.
        considered = 0
        for site, source, home, _ in sites:
            if len(valid_stations) >= top_k:
                break
            considered += 1
            station = dict(rank=len(valid_stations)+1, pose=site.tolist(), source=source,
                           direct_geometry_cost=station_key((site,))[0],
                           station_xy_key=np.round(site[:2]/.05).astype(int).tolist(),
                           fixed_seed=home.tolist(), heights=[],
                           base_path_wall_ms=0.)
            # 与在线流程一样先检查底盘 XY/yaw；各候选高度另检查最终升降段。
            tick = time.perf_counter()
            path = app.world.path(start[:3], site)
            station['base_path_wall_ms'] = (time.perf_counter()-tick)*1000
            station['base_path_valid'] = path is not None
            station['base_path'] = None if path is None else path.tolist()
            if path is None:
                station['reason'] = 'no_checked_base_path'
                station_rows.append(station)
                continue
            tick = time.perf_counter()
            flange_home = app.fk(home)
            valid_height_count = 0
            for height in snapshot['heights']:
                path4 = np.column_stack([path, np.full(len(path), start[3])])
                path4[-1, 3] = height
                base_valid = all(app.world.segment_free(a, b) for a, b in
                                 zip(np.vstack([start, path4])[:-1], path4))
                station['heights'].append(dict(height_m=height, base_path_valid=base_valid))
                if not base_valid:
                    continue
                valid_height_count += 1
                inverse_base = np.linalg.inv(base_tf(site, height))
                for marker, views in snapshot['views'].items():
                    for view in views:
                        camera_world = np.asarray(view['camera'])
                        camera_goal = inverse_base @ camera_world
                        if np.linalg.norm(camera_goal[:3, 3] - app.model.bound_center) > (
                                app.model.bound_radius + np.linalg.norm(app.flange_camera[:3, 3]) + .001):
                            continue
                        target = camera_goal @ app.camera_flange
                        pe, ae = errors(flange_home, target)
                        stage = view['degradation_stage']
                        identity = [site.tolist(), height, marker, stage, view['tier'],
                                    view['roll_deg'], view['camera']]
                        candidate_id = hashlib.sha256(json.dumps(identity).encode()).hexdigest()[:20]
                        row = dict(candidate_id=candidate_id, marker_id=int(marker),
                                   station_rank=station['rank'], station_pose=site.tolist(),
                                   base_height_m=height, degradation_stage=stage,
                                   camera_roll_deg=view['roll_deg'], marker_world=view['marker_world'],
                                   tcp_target_pose=target.tolist(), station_home=home.tolist(),
                                   geometry_score=float(pe + .15*ae))
                        group = (station['rank'], int(marker), stage)
                        chosen = groups.setdefault(group, [])
                        chosen.append(row)
                        chosen.sort(key=candidate_sort_key)
                        del chosen[top_k:]
            view_ms += (time.perf_counter()-tick)*1000
            if valid_height_count:
                valid_stations.append(station)
                station_rows.append(station)
            else:
                station['reason'] = 'no_collision_free_height_transition'
                station_rows.append(station)
        filters[name] = dict(quantized_xy=len(xy), sites_after_footprint=len(sites),
                             station_limit=top_k,
                             station_candidates_considered=considered,
                             stations_beyond_limit=max(0, len(sites)-considered),
                             shared_filter_rejections=group_rejections,
                             filter_and_sort_ms=filter_ms, view_generation_ms=view_ms,
                             stations=station_rows)
    intersections = {}
    for left, right in (('old_map_inverse', 'new_map_inverse'),
                        ('old_map_inverse', 'geometric_fallback'),
                        ('new_map_inverse', 'geometric_fallback')):
        a, b = xy_by_source[left].keys(), xy_by_source[right].keys()
        intersections[f'{left}:{right}'] = dict(intersection=len(a & b), union=len(a | b),
                                                left_only=len(a - b), right_only=len(b - a),
                                                left_only_keys=sorted(a-b), right_only_keys=sorted(b-a))
    counts = dict(raw_xy=dict(raw), queries=dict(queries), intersections=intersections,
                  input_snapshot_only_read=True,
                  nomination_snapshot_read_ms=nomination_read_ms,
                  inverse_query_recompute_ms=query_recompute_ms, filters=filters)
    return all_selected, counts


def run_candidate_pool_ik_ablation(app):
    """对冻结目标做固定 K / 单 Seed 的实际 MoveIt IK 与双向路径精查。"""
    pool_path = app.args.candidate_pool_ik
    station_data_path = app.args.selected_station_data
    pool_stat = pool_path.stat()
    selected_station = json.loads(station_data_path.read_text())
    header = pool_header(pool_path)
    expected_scene_hash = header['collision_map_sha256']
    actual_scene_hash = hashlib.sha256(app.args.collision_map.read_bytes()).hexdigest()
    if expected_scene_hash != actual_scene_hash:
        raise RuntimeError('frozen candidate pool collision-map hash differs from replay scene')
    _load_frozen_calibration(app, station_data_path.parent)
    pool_select_tick = time.perf_counter()
    if app.args.candidate_nomination_replay:
        selected, pool_counts = app.replay_station_nominations(pool_path, selected_station)
    else:
        selected, pool_counts = select_fixed_pool_candidates(
            pool_path, app.args.candidate_pool_station, app.args.candidate_pool_top_k,
            app.args.candidate_pool_target)
        selected = {name: selected[name] for name in app.args.candidate_strategies}
    pool_select_ms = (time.perf_counter()-pool_select_tick)*1000

    from maps import MapQuery
    from run import read_raw

    map_queries = {}
    map_load_ms = {}
    for name, path in (('old_map', app.args.candidate_old_map),
                       ('new_map', app.args.candidate_new_map)):
        for filename, field in (('manifest.json', 'manifest_sha256'),
                                ('rm4d.npz', 'index_sha256')):
            if hashlib.sha256((path/filename).read_bytes()).hexdigest() != header['candidate_maps'][name][field]:
                raise RuntimeError(f'frozen pool {name} differs from replay {filename}')
        if app.args.candidate_nomination_replay:
            continue  # 提名组只有冻结逆查输入，精查不查询地图。
        if path.resolve() == Path(app.args.map_data).resolve():
            map_queries[name] = app.map
            continue
        tick = time.perf_counter()
        raw = read_raw(path)
        with np.load(path/'rm4d.npz', allow_pickle=False) as index:
            map_queries[name] = MapQuery(index, raw['q'], raw['pose'],
                                         app.map_config, 'rm4d', app.model)
        map_load_ms[name] = (time.perf_counter()-tick)*1000

    fixed_seed = np.asarray(selected_station['station_home'], dtype=float)
    summary = dict(
        scope=('固定候选池内真实 /compute_ik 请求、MoveIt 状态有效性及双向路径；'
               '非全任务巡检验收'),
        pool_path=str(pool_path.resolve()), pool_file_bytes=pool_stat.st_size,
        scene_collision_map_sha256=actual_scene_hash,
        nomination_replay=app.args.candidate_nomination_replay,
        pool_selection_ms=pool_select_ms, additional_map_load_ms=map_load_ms,
        station=int(app.args.candidate_pool_station),
        target_id=app.args.candidate_pool_target,
        top_k=int(app.args.candidate_pool_top_k),
        max_seed_requests_per_candidate=1, timeout_s=.05,
        avoid_collisions=True, cache_enabled=False,
        map_seed_miss_policy='miss remains candidate; nearest map representative is still tried as its one experimental Seed',
        fixed_nonmap_seed=fixed_seed.tolist(), pool_counts=pool_counts,
        strategies={},
        limitations=[
            'A Seed failure is one finite-time request result, not a mathematical unreachable proof.',
            'All groups share frozen perception, fixed K and downstream checks; nomination groups vary the nominated station only.',
            'This experiment does not execute the robot or verify base arrival/photo acceptance.',
            'One target or one case is a representative ablation, not four-case success-rate evidence.'
        ])
    strategy_seeds = {
        'G': 'fixed', 'B-old': 'fixed', 'B-new': 'fixed',
        'S-old': 'old_map', 'S-new': 'new_map',
        'BS-old': 'old_map', 'BS-new': 'new_map',
    }
    records = []
    app.until(lambda: app.base is not None, 10)
    for strategy, groups in selected.items():
        strategy_started = time.perf_counter()
        strategy_records = []
        for group in sorted(groups):
            for rank, candidate in enumerate(groups[group], 1):
                target = np.asarray(candidate['tcp_target_pose'], dtype=float)
                site = np.asarray(candidate['station_pose'], dtype=float)
                height = float(candidate['base_height_m'])
                app.sync_scene(site, height)
                home = np.asarray(candidate.get('station_home', fixed_seed))
                source = strategy_seeds.get(strategy, 'fixed')
                seed_query_ms = 0.
                if source == 'fixed':
                    seed = fixed_seed.copy()
                else:
                    tick = time.perf_counter()
                    values = map_queries[source].seeds(target, count=1)
                    seed_query_ms = (time.perf_counter()-tick)*1000
                    if not values:
                        raise RuntimeError(f'{source} returned no seed witnesses')
                    seed = np.asarray(values[0], dtype=float)
                if source != 'fixed':
                    actual_hit = bool(map_queries[source].hit(target))
                    expected_hit = bool(candidate[f'{source}_hit'])
                    if actual_hit != expected_hit:
                        raise RuntimeError(f'frozen {source} hit changed for {candidate["candidate_id"]}')
                request_rows = []
                solutions = app.ik(
                    target, [seed], timeout_s=.05,
                    on_request=lambda row: request_rows.append(dict(
                        seed_rank=int(row['seed_rank']), seed=np.asarray(row['seed']).tolist(),
                        ik_response_success=bool(row['ik_success']),
                        moveit_error_code=row.get('error_code'),
                        state_valid=(True if row['accepted'] or row['reason'] == 'duplicate_solution'
                                     else False if row['reason'] == 'collision_or_state_invalid'
                                     else None),
                        accepted=bool(row['accepted']), reason=row['reason'],
                        client_wall_ms=float(row['duration_ms']))))
                result = dict(
                    strategy=strategy, candidate_id=candidate['candidate_id'],
                    marker_id=int(candidate['marker_id']),
                    rank=rank, station_rank=candidate.get('station_rank'),
                    degradation_stage=int(candidate['degradation_stage']),
                    station_pose=site.tolist(), base_height_m=height,
                    camera_roll_deg=float(candidate['camera_roll_deg']),
                    old_map_hit=candidate.get('old_map_hit'),
                    new_map_hit=candidate.get('new_map_hit'),
                    seed_source=source, seed=seed.tolist(), seed_query_wall_ms=seed_query_ms,
                    ik_requests=request_rows,
                    ik_response_success=bool(request_rows and request_rows[0]['ik_response_success']),
                    state_valid=(request_rows[0]['state_valid'] if request_rows else None),
                    solution=None, view_rejection=None, outbound_path_valid=None, inbound_path_valid=None,
                    path_plan_wall_ms=0.)
                if solutions:
                    joints = solutions[0]
                    result['solution'] = joints.tolist()
                    stage = result['degradation_stage']
                    _, _, outside_gate = view_joint_metrics(
                        joints, home, VIEW_JOINT_GATES[stage], joint_limits=LIMITS)
                    if outside_gate:
                        result['view_rejection'] = 'view_degradation_limit'
                    else:
                        camera = base_tf(site, height) @ app.fk(joints) @ app.flange_camera
                        result['view_rejection'] = app.world.visible(
                            np.asarray(candidate['marker_world']), camera, app.intrinsics, app.shape)
                if solutions and result['view_rejection'] is None:
                    tick = time.perf_counter()
                    outbound = app.plan(home, app.joints_goal(joints), .55)
                    result['outbound_path_valid'] = (
                        outbound is not None and app.audit(
                            np.vstack([home, app.trajectory_q(outbound)])))
                    if result['outbound_path_valid']:
                        inbound = app.plan(joints, app.joints_goal(home), .55)
                        result['inbound_path_valid'] = (
                            inbound is not None and app.audit(
                                np.vstack([joints, app.trajectory_q(inbound)])))
                    else:
                        result['inbound_path_valid'] = False
                    result['path_plan_wall_ms'] = (time.perf_counter()-tick)*1000
                strategy_records.append(result)
                records.append(result)
        durations = [request['client_wall_ms'] for row in strategy_records
                     for request in row['ik_requests']]
        summary['strategies'][strategy] = dict(
            candidate_count=len(strategy_records),
            ik_response_success=sum(row['ik_response_success'] for row in strategy_records),
            collision_state_valid=sum(row['state_valid'] is True for row in strategy_records),
            outbound_path_valid=sum(row['outbound_path_valid'] is True for row in strategy_records),
            inbound_path_valid=sum(row['inbound_path_valid'] is True for row in strategy_records),
            fully_valid_path=sum(row['outbound_path_valid'] is True and
                                 row['inbound_path_valid'] is True for row in strategy_records),
            seed_query_wall_ms=sum(row['seed_query_wall_ms'] for row in strategy_records),
            path_plan_wall_ms=sum(row['path_plan_wall_ms'] for row in strategy_records),
            total_validation_wall_ms=(time.perf_counter()-strategy_started)*1000,
            ik_client_wall_ms=sum(durations),
            ik_wall_ms_p50=float(np.percentile(durations, 50)) if durations else None)
    summary['results'] = records
    summary['actual_ik_requests'] = sum(len(row['ik_requests']) for row in records)
    summary['moveit_planning_calls'] = app.stats.get('planning_calls', 0)
    app.write('candidate_pool_ik_ablation.json', summary)
    return summary


def run_candidate_pool_repeatability(app):
    """随机交错执行每个唯一请求指纹恰好 N 次，并复用其候选归属。"""
    pool_path = app.args.candidate_pool_ik
    station_path = app.args.selected_station_data
    header = pool_header(pool_path)
    scene_hash = hashlib.sha256(app.args.collision_map.read_bytes()).hexdigest()
    if header['collision_map_sha256'] != scene_hash:
        raise RuntimeError('frozen candidate pool collision-map hash mismatch')
    station_data = json.loads(station_path.read_text())
    _load_frozen_calibration(app, station_path.parent)
    selected, counts = select_fixed_pool_candidates(
        pool_path, app.args.candidate_pool_station, app.args.candidate_pool_top_k,
        app.args.candidate_pool_target)
    selected = {name: selected[name] for name in ('G', 'B-old', 'B-new')}
    app.until(lambda: app.base is not None, 10)
    seed = np.asarray(station_data['station_home'], dtype=float)
    import xml.etree.ElementTree as ET
    model_bytes = ET.tostring(app.robot_xml, encoding='unicode').encode()
    model_sha = hashlib.sha256(model_bytes).hexdigest()
    requests = {}
    for strategy, groups in selected.items():
        for group in sorted(groups):
            for rank, candidate in enumerate(groups[group], 1):
                target = np.asarray(candidate['tcp_target_pose'], dtype=float)
                site = np.asarray(candidate['station_pose'], dtype=float)
                height = float(candidate['base_height_m'])
                scene_context = dict(collision_map_sha256=scene_hash,
                                     station_pose=np.round(site, 9).tolist(),
                                     base_height_m=height, robot_model_sha256=model_sha)
                scene_fingerprint = hashlib.sha256(json.dumps(
                    scene_context, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
                request_input = dict(
                    group='rm_group', ik_link='Link6', pose_frame='base_link', constraints=[],
                    seed_joint_names=list(NAMES), target_tcp=target.tolist(), seed=seed.tolist(),
                    timeout_s=.05, avoid_collisions=True, planning_scene_sync_applied=True,
                    planning_scene_fingerprint=scene_fingerprint)
                fingerprint = hashlib.sha256(json.dumps(
                    request_input, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
                row = requests.setdefault(fingerprint, dict(
                    input_fingerprint=fingerprint, request_input=request_input,
                    scene_context=scene_context, target=target, site=site, height=height,
                    associations=[]))
                association = dict(strategy=strategy, candidate_id=candidate['candidate_id'],
                                   rank=rank, marker_id=int(candidate['marker_id']),
                                   degradation_stage=int(candidate['degradation_stage']),
                                   marker_world=candidate['marker_world'])
                if not any((old['strategy'], old['candidate_id']) ==
                           (strategy, candidate['candidate_id']) for old in row['associations']):
                    row['associations'].append(association)

    rounds = app.args.candidate_repeat_count
    rng = random.Random(app.args.candidate_repeat_seed)
    tasks = []
    for repeat in range(1, rounds+1):
        block = list(requests)
        rng.shuffle(block)
        tasks.extend((fingerprint, repeat) for fingerprint in block)
    summary = dict(
        scope='case1 frozen view pool; each exact IK input fingerprint is requested exactly N times',
        pool_path=str(pool_path.resolve()), pool_sha256=file_sha256(pool_path),
        scene_collision_map_sha256=scene_hash, top_k=app.args.candidate_pool_top_k,
        repeat_count=rounds, random_seed=app.args.candidate_repeat_seed,
        timeout_s=.05, avoid_collisions=True, cache_enabled=False,
        ik_group='rm_group', ik_link='Link6', request_frame='base_link',
        planning_scene_fingerprint_fields=['collision_map_sha256', 'station_pose',
                                           'base_height_m', 'robot_model_sha256'],
        pool_counts=counts, unique_input_fingerprints=len(requests),
        randomized_request_order=[], results=[])
    started_all = time.monotonic_ns()
    for order, (fingerprint, repeat) in enumerate(tasks, 1):
        row = requests[fingerprint]
        app.sync_scene(row['site'], row['height'])
        request_rows = []
        started_ns = time.monotonic_ns()
        solutions = app.ik(row['target'], [seed], timeout_s=.05,
                            on_request=lambda value: request_rows.append(dict(
                                error_code=value.get('error_code'),
                                ik_response_success=bool(value['ik_success']),
                                state_valid=(True if value['accepted'] or value['reason'] == 'duplicate_solution'
                                             else False if value['reason'] == 'collision_or_state_invalid'
                                             else None),
                                reason=value['reason'], client_wall_ms=float(value['duration_ms']),
                                solution=None if value.get('solution') is None else
                                np.asarray(value['solution']).tolist())))
        ended_ns = time.monotonic_ns()
        joints = solutions[0] if solutions else None
        evaluations = []
        for association in row['associations']:
            rejected = None
            outbound_valid = inbound_valid = None
            path_ms = 0.
            if joints is not None:
                stage = association['degradation_stage']
                _, _, outside_gate = view_joint_metrics(
                    joints, seed, VIEW_JOINT_GATES[stage], joint_limits=LIMITS)
                if outside_gate:
                    rejected = 'view_degradation_limit'
                else:
                    camera = base_tf(row['site'], row['height']) @ app.fk(joints) @ app.flange_camera
                    rejected = app.world.visible(np.asarray(association['marker_world']), camera,
                                                  app.intrinsics, app.shape)
                if rejected is None:
                    tick = time.perf_counter()
                    outbound = app.plan(seed, app.joints_goal(joints), .55)
                    outbound_valid = outbound is not None and app.audit(
                        np.vstack([seed, app.trajectory_q(outbound)]))
                    if outbound_valid:
                        inbound = app.plan(joints, app.joints_goal(seed), .55)
                        inbound_valid = inbound is not None and app.audit(
                            np.vstack([joints, app.trajectory_q(inbound)]))
                    else:
                        inbound_valid = False
                    path_ms = (time.perf_counter()-tick)*1000
            evaluations.append(dict(**{k: association[k] for k in
                                      ('strategy', 'candidate_id', 'rank', 'marker_id',
                                       'degradation_stage')},
                                    view_rejection=rejected,
                                    outbound_path_valid=outbound_valid,
                                    inbound_path_valid=inbound_valid,
                                    path_plan_wall_ms=path_ms))
        summary['randomized_request_order'].append(fingerprint)
        summary['results'].append(dict(
            request_order=order, repeat=repeat, input_fingerprint=fingerprint,
            request_input=row['request_input'], planning_scene_context=row['scene_context'],
            request_started_monotonic_ns=started_ns, request_ended_monotonic_ns=ended_ns,
            request_wall_ms=(ended_ns-started_ns)/1e6,
            ik_response=request_rows[0] if request_rows else None,
            candidate_evaluations=evaluations))
    summary['elapsed_wall_s'] = (time.monotonic_ns()-started_all)/1e9
    summary['actual_ik_requests'] = len(summary['results'])
    summary['candidate_evaluation_count'] = sum(
        len(row['candidate_evaluations']) for row in summary['results'])
    summary['moveit_planning_calls'] = app.stats.get('planning_calls', 0)
    summary['aggregates'] = {}
    for strategy in ('G', 'B-old', 'B-new'):
        evaluations = [(request, evaluation)
                       for request in summary['results']
                       for evaluation in request['candidate_evaluations']
                       if evaluation['strategy'] == strategy]
        summary['aggregates'][strategy] = dict(
            candidate_evaluations=len(evaluations),
            ik_success=sum(bool(request['ik_response']['ik_response_success'])
                           for request, _ in evaluations),
            state_valid=sum(request['ik_response']['state_valid'] is True
                            for request, _ in evaluations),
            degradation_pass=sum(evaluation['view_rejection'] is None
                                 for _, evaluation in evaluations),
            outbound_path_valid=sum(evaluation['outbound_path_valid'] is True
                                    for _, evaluation in evaluations),
            inbound_path_valid=sum(evaluation['inbound_path_valid'] is True
                                   for _, evaluation in evaluations))
    by_input = {}
    for row in summary['results']:
        by_input.setdefault(row['input_fingerprint'], []).append(row)
    summary['repeat_disagreements'] = [dict(
        input_fingerprint=fingerprint,
        ik_signatures=[(row['ik_response']['ik_response_success'],
                        row['ik_response']['error_code'], row['ik_response']['state_valid'])
                       for row in rows])
        for fingerprint, rows in by_input.items()
        if len({(row['ik_response']['ik_response_success'], row['ik_response']['error_code'],
                 row['ik_response']['state_valid']) for row in rows}) > 1]
    app.write('candidate_pool_repeatability.json', summary)
    return summary
