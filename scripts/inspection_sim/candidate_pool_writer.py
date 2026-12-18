"""生成冻结候选池和逐行压缩记录。"""

import gzip
import hashlib
import json

import numpy as np


def freeze_candidate(candidate, map_reductions, candidates):
    """冻结一次实际生成的视点候选；缓存命中只作排序线索，不作可达结论。"""
    stable_fields = dict(
        stage=candidate['stage'], tier=int(candidate['tier']),
        marker_id=int(candidate['marker_id']),
        station_pose=np.round(candidate['station_pose'], 6).tolist(),
        base_height_m=round(float(candidate['base_height_m']), 6),
        degradation_stage=int(candidate['degradation_stage']),
        camera_roll_deg=round(float(candidate['camera_roll_deg']), 6),
        camera_world=np.round(candidate['camera_world'], 6).tolist(),
        tcp_target_pose=np.round(candidate['tcp_target_pose'], 6).tolist(),
    )
    canonical = json.dumps(stable_fields, sort_keys=True, separators=(',', ':'))
    candidate_id = hashlib.sha256(canonical.encode()).hexdigest()[:20]
    frozen = dict(candidate_id=candidate_id, **candidate)
    for name, reduction in map_reductions.items():
        target = np.asarray(candidate['tcp_target_pose'], dtype=float)
        try:
            key = reduction.get_indices_for_ee_pose(target)
            frozen[f'{name}_hit'] = bool(reduction.map[key])
        except IndexError:
            frozen[f'{name}_hit'] = False
    # 同一阶段重复生成的相同候选按 ID 去重。
    candidates.setdefault(candidate_id, frozen)
    return candidate_id


def record_generation_event(event, stable_key, keys, events):
    """重复站位搜索可能复用同一批观测；只保存一次相同的生成输入。"""
    key = json.dumps(stable_key, sort_keys=True, separators=(',', ':'))
    if key in keys:
        return
    keys.add(key)
    events.append(event)


def write_candidate_pool(path, *, candidate_maps, map_data, optimization_config,
                         collision_map, generation_events, candidates, json_default):
    """按兼容回放工具的字段、顺序和内容散列写入候选池。"""
    capture = dict(
        schema=1,
        scope='当前仿真在线生成候选的冻结快照；不含未访问的动态场景分支',
        candidate_maps=candidate_maps,
        active_map=str(map_data.resolve()),
        optimization_config=str(optimization_config.resolve()),
        collision_map_sha256=hashlib.sha256(collision_map.read_bytes()).hexdigest(),
        generation_events=generation_events,
        candidates=list(candidates.values()))
    pool_hash = hashlib.sha256()
    for section in ('candidate_maps', 'active_map', 'optimization_config',
                    'collision_map_sha256', 'generation_events',
                    'candidates'):
        value = capture[section]
        if section in ('generation_events', 'candidates'):
            for row in value:
                pool_hash.update(json.dumps(
                    row, default=json_default, sort_keys=True,
                    separators=(',', ':')).encode())
                pool_hash.update(b'\n')
        else:
            pool_hash.update(json.dumps(
                value, default=json_default, sort_keys=True,
                separators=(',', ':')).encode())
            pool_hash.update(b'\n')
    with gzip.open(path, 'wt', encoding='utf-8',
                   compresslevel=2) as stream:
        # 数组名独占一行；每条记录紧凑存储，重放不解压整份文件到内存。
        stream.write('{\n')
        for index, (key, value) in enumerate(capture.items()):
            if index:
                stream.write(',\n')
            stream.write(json.dumps(key) + ': ')
            if key in ('generation_events', 'candidates'):
                stream.write('[\n')
                for row_index, row in enumerate(value):
                    if row_index:
                        stream.write(',\n')
                    stream.write(json.dumps(row, default=json_default, separators=(',', ':')))
                stream.write('\n]')
            else:
                stream.write(json.dumps(value, default=json_default, separators=(',', ':')))
        stream.write('\n}\n')
    return dict(
        candidate_count=len(candidates),
        generation_event_count=len(generation_events),
        content_sha256=pool_hash.hexdigest(),
        file=path.name)
