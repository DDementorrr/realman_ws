#!/usr/bin/env python3
"""按目标、退化档、排序名次重算冻结池局部可行性与 K 覆盖。"""
import argparse
import hashlib
import json
from pathlib import Path

from run_mobile_inspection import iter_json_array


def digest(value):
    payload = json.dumps(value, sort_keys=True, separators=(',', ':'))
    return hashlib.sha256(payload.encode()).hexdigest()


def is_qualified(row):
    return (row.get('ik_response_success') is True and row.get('state_valid') is True
            and row.get('view_rejection') is None
            and row.get('outbound_path_valid') is True
            and row.get('inbound_path_valid') is True)


def summarize_target(entries, k):
    by_stage = {}
    for entry in entries:
        if entry['rank'] > k:
            continue
        by_stage.setdefault(entry['stage'], []).append(entry)
    for stage in sorted(by_stage):
        # 同一精确 TCP/Seed/场景请求即使因不同档或候选 ID 重复出现，也只算一次。
        requests = {}
        for entry in sorted(by_stage[stage], key=lambda row: row['rank']):
            requests.setdefault(entry['request_fingerprint'], entry)
        passing = [entry for entry in requests.values() if entry['qualified']]
        if passing:
            first = min(passing, key=lambda row: row['rank'])
            return dict(covered=True, best_stage=stage, first_qualified_rank=first['rank'])
    return dict(covered=False, best_stage=None, first_qualified_rank=None)


def candidate_request_fingerprint(candidate, scene_hash):
    return digest(dict(
        group='rm_group', ik_link='Link6', pose_frame='base_link',
        target_tcp=candidate['tcp_target_pose'], seed=candidate['seed'],
        timeout_s=.05, avoid_collisions=True, collision_map_sha256=scene_hash,
        station_pose=[round(float(value), 9) for value in candidate['station_pose']],
        base_height_m=float(candidate['base_height_m'])))


def load_case(case, root):
    if case == 'case1':
        path = root/'ordering-repeatability-case1-r4/case1/run/candidate_pool_repeatability.json'
        data = json.loads(path.read_text())
        entries = []
        candidate_rows = {}
        fingerprints_by_strategy = {}
        for request in data['results']:
            response = request['ik_response']
            for association in request['candidate_evaluations']:
                row = dict(strategy=association['strategy'], marker=association['marker_id'],
                           stage=association['degradation_stage'], rank=association['rank'],
                           candidate_id=association['candidate_id'],
                           request_fingerprint=request['input_fingerprint'],
                           ik_response_success=response['ik_response_success'],
                           state_valid=response.get('state_valid'),
                           view_rejection=association.get('view_rejection'),
                           outbound_path_valid=association.get('outbound_path_valid'),
                           inbound_path_valid=association.get('inbound_path_valid'))
                row['qualified'] = is_qualified(row)
                entries.append(row)
                candidate_rows.setdefault((row['strategy'], row['candidate_id']), row)
                fingerprints_by_strategy.setdefault(row['strategy'], set()).add(row['request_fingerprint'])
        source = dict(path=str(path), data=data,
                      candidate_count_by_strategy={name: sum(key[0] == name for key in candidate_rows)
                                                   for name in ('G', 'B-old', 'B-new')},
                      exact_request_count_by_strategy={name: len(fingerprints_by_strategy.get(name, set()))
                                                       for name in ('G', 'B-old', 'B-new')},
                      exact_request_count_union=len({row['request_fingerprint'] for row in entries}))
        return entries, source

    path = root/f'extension-replay-{case}/{case}/run/candidate_pool_ik_ablation.json'
    data = json.loads(path.read_text())
    capture = root/f'extension-capture-{case}/{case}'
    pool = capture/'run/candidate_pool.json.gz'
    collision = capture/'scene/collision_map.json'
    scene_hash = data['scene_collision_map_sha256']
    ids = {row['candidate_id'] for row in data['results']}
    candidates = {}
    for candidate in iter_json_array(pool, 'candidates'):
        if candidate.get('candidate_id') in ids:
            candidates[candidate['candidate_id']] = candidate
            if len(candidates) == len(ids):
                break
    if len(candidates) != len(ids):
        raise RuntimeError(f'{case}: frozen pool candidate IDs missing')
    entries = []
    fingerprints_by_strategy = {}
    for result in data['results']:
        candidate = dict(candidates[result['candidate_id']])
        candidate['seed'] = result['seed']
        row = dict(strategy=result['strategy'], marker=result['marker_id'],
                   stage=result['degradation_stage'], rank=result['rank'],
                   candidate_id=result['candidate_id'],
                   request_fingerprint=candidate_request_fingerprint(candidate, scene_hash),
                   ik_response_success=result['ik_response_success'],
                   state_valid=result['state_valid'], view_rejection=result['view_rejection'],
                   outbound_path_valid=result['outbound_path_valid'],
                   inbound_path_valid=result['inbound_path_valid'])
        row['qualified'] = is_qualified(row)
        entries.append(row)
        fingerprints_by_strategy.setdefault(row['strategy'], set()).add(row['request_fingerprint'])
    candidate_count = {name: len({row['candidate_id'] for row in entries if row['strategy'] == name})
                       for name in ('G', 'B-old')}
    exact_count = {name: len(fingerprints_by_strategy.get(name, set())) for name in ('G', 'B-old')}
    source = dict(path=str(path), pool=str(pool), pool_sha256=hashlib.sha256(pool.read_bytes()).hexdigest(),
                  collision_map=str(collision), collision_map_sha256=scene_hash,
                  candidate_count_by_strategy=candidate_count,
                  exact_request_count_by_strategy=exact_count,
                  exact_request_count_union=len({row['request_fingerprint'] for row in entries}))
    return entries, source


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--records-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    summary = {'scope': 'fixed station; original camera-roll/degradation candidates; pass requires IK state, original view rule and bidirectional path',
               'cases': {}}
    for case in ('case1', 'case2', 'case3', 'case4'):
        entries, source = load_case(case, args.records_root)
        targets = sorted({row['marker'] for row in entries})
        target_rows = []
        for marker in targets:
            per_strategy = {}
            for strategy in ('G', 'B-old'):
                subset = [row for row in entries if row['marker'] == marker and row['strategy'] == strategy]
                per_strategy[strategy] = dict(
                    candidate_rows=len({row['candidate_id'] for row in subset}),
                    exact_request_count=len({row['request_fingerprint'] for row in subset}),
                    K1=summarize_target(subset, 1), K2=summarize_target(subset, 2))
            target_rows.append(dict(marker_id=marker, strategies=per_strategy))
        case_summary = dict(source=source, targets=target_rows)
        for k in (1, 2):
            for strategy in ('G', 'B-old'):
                covered = sum(row['strategies'][strategy][f'K{k}']['covered'] for row in target_rows)
                case_summary.setdefault('station_coverage', {}).setdefault(strategy, {})[f'K{k}'] = dict(
                    covered_targets=covered, total_targets=len(target_rows),
                    all_targets_covered=covered == len(target_rows))
        summary['cases'][case] = case_summary
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(summary, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps({case: dict(
        targets=[dict(marker_id=row['marker_id'], **{
            strategy: dict(K1=row['strategies'][strategy]['K1'], K2=row['strategies'][strategy]['K2'])
            for strategy in ('G', 'B-old')}) for row in value['targets']],
        station_coverage=value['station_coverage']) for case, value in summary['cases'].items()},
        ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
