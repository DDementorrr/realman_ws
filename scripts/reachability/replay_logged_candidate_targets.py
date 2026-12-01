#!/usr/bin/env python3
"""重放移动巡检日志中的 IK 目标，只比较地图命中、Seed 几何误差和排序代理。"""
import argparse
import json
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from maps import MapQuery
from model import RM65Model
from run import read_raw


def load_map(path, cfg, model):
    raw = read_raw(path)
    with np.load(path / 'rm4d.npz', allow_pickle=False) as index:
        query = MapQuery(index, raw['q'], raw['pose'], cfg, 'rm4d', model)
    return query


def candidate_id_parts(value):
    stage, marker_id, order = value.split(':', 2)
    return stage, int(marker_id), int(order)


def rotation_error(a, b):
    return float(Rotation.from_matrix(a[:3, :3] @ b[:3, :3].T).magnitude())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--records', type=Path, required=True,
                        help='包含 caseN/run/ik_requests.jsonl 的实验组目录')
    parser.add_argument('--cases', type=int, nargs='+', default=[1, 2, 3, 4],
                        help='要读取的 case 编号，默认 1 2 3 4')
    parser.add_argument('--old-map', type=Path, required=True, help='旧图目录，含索引和采样分片')
    parser.add_argument('--new-map', type=Path, required=True, help='新图目录，含索引和采样分片')
    parser.add_argument('--model-config', type=Path, required=True,
                        help='两图共同使用的模型及查询配置 JSON')
    parser.add_argument('--top-k', type=int, default=2, help='每个 case/目标/阶段保留的候选数，默认 2')
    parser.add_argument('--output', type=Path, required=True, help='尚不存在的输出 JSON 路径')
    args = parser.parse_args()
    if args.top_k < 1 or min(args.cases) < 1:
        parser.error('--top-k 和 --cases 编号必须为正整数')
    if args.output.exists():
        parser.error(f'输出已存在，请选择新路径：{args.output}')
    case_numbers = sorted(set(args.cases))

    grouped_rows = defaultdict(list)
    for case_number in case_numbers:
        request_log = args.records / f'case{case_number}/run/ik_requests.jsonl'
        with request_log.open(encoding='utf-8') as stream:
            for line in stream:
                row = json.loads(line)
                # 预筛拒绝也可能写入请求日志，但没有 Seed 请求，不纳入本重放池。
                if row.get('seed_rank') is not None:
                    grouped_rows[(case_number, row['view_candidate_id'])].append(row)

    cfg = json.loads(args.model_config.read_text(encoding='utf-8'))
    model = RM65Model(cfg)
    old_query = load_map(args.old_map, cfg, model)
    new_query = load_map(args.new_map, cfg, model)
    limits = model.limits[:, 1] - model.limits[:, 0]

    candidates = []
    for (case_number, candidate_id), rows in sorted(grouped_rows.items()):
        stage, marker_id, order = candidate_id_parts(candidate_id)
        target = np.asarray(rows[0]['tcp_target_pose'], dtype=float)
        if any(not np.allclose(target, row['tcp_target_pose'], atol=1e-8) for row in rows[1:]):
            raise ValueError(f'inconsistent target pose for {case_number}:{candidate_id}')
        old_hit = old_query.hit(target)
        new_hit = new_query.hit(target)
        old_seeds = old_query.seeds(target, count=2)
        new_seeds = new_query.seeds(target, count=2)
        observed_solutions = [np.asarray(row['solution'], dtype=float) for row in rows
                              if row.get('ik_accepted') and row.get('solution') is not None]

        def seed_metrics(seeds):
            values = []
            for seed in seeds:
                fk = model.fk(seed)
                nearest_solution_distance = min(
                    (float(np.linalg.norm((seed - solution) / limits)) for solution in observed_solutions),
                    default=None)
                values.append(dict(
                    position_error_m=float(np.linalg.norm(fk[:3, 3] - target[:3, 3])),
                    orientation_error_deg=float(np.rad2deg(rotation_error(fk, target))),
                    nearest_observed_success_solution_normalized_joint_distance=nearest_solution_distance))
            return values

        candidates.append(dict(
            case=case_number, candidate_id=candidate_id, marker_id=marker_id,
            degradation_stage=stage, stable_order=order,
            tcp_target_pose=target.tolist(), old_map_hit=old_hit, new_map_hit=new_hit,
            old_map_seed_count=len(old_seeds), new_map_seed_count=len(new_seeds),
            old_map_seed_metrics=seed_metrics(old_seeds), new_map_seed_metrics=seed_metrics(new_seeds),
            observed_ik_requests=len(rows),
            observed_ik_success=any(row.get('ik_success') for row in rows),
            observed_collision_valid=any(row.get('collision_valid') is True for row in rows),
            observed_path_valid=any(row.get('path_valid') is True for row in rows),
            observed_selected=any(row.get('selected') for row in rows),
            observed_ik_wall_ms=sum(float(row.get('ik_duration_ms', 0.)) for row in rows)))

    cohorts = defaultdict(list)
    for candidate in candidates:
        key = (candidate['case'], candidate['marker_id'], candidate['degradation_stage'])
        cohorts[key].append(candidate)

    top_k = args.top_k
    top_k_results = []
    for (case_number, marker_id, stage), rows in sorted(cohorts.items()):
        strategies = {
            'G_stable_order': sorted(rows, key=lambda row: row['stable_order']),
            'B_old_hit_first': sorted(rows, key=lambda row: (not row['old_map_hit'], row['stable_order'])),
            'B_new_hit_first': sorted(rows, key=lambda row: (not row['new_map_hit'], row['stable_order'])),
        }
        for name, ordered in strategies.items():
            chosen = ordered[:top_k]
            top_k_results.append(dict(
                case=case_number, marker_id=marker_id, degradation_stage=stage,
                strategy=name, logged_candidate_count=len(rows), top_k=top_k,
                top_k_ids=[row['candidate_id'] for row in chosen],
                top_k_map_hits=sum(row['old_map_hit' if 'old' in name else 'new_map_hit']
                                   for row in chosen) if name != 'G_stable_order' else None,
                top_k_any_ik_success=any(row['observed_ik_success'] for row in chosen),
                top_k_any_collision_valid=any(row['observed_collision_valid'] for row in chosen),
                top_k_any_path_valid=any(row['observed_path_valid'] for row in chosen),
                top_k_any_selected=any(row['observed_selected'] for row in chosen)))

    summary = {}
    for map_name in ('old_map', 'new_map'):
        hit_key = f'{map_name}_hit'
        seed_key = f'{map_name}_seed_count'
        summary[map_name] = dict(
            logged_candidate_count=len(candidates),
            hit_candidates=sum(candidate[hit_key] for candidate in candidates),
            hit_rate=(sum(candidate[hit_key] for candidate in candidates) / len(candidates)
                      if candidates else None),
            candidates_with_seed=sum(candidate[seed_key] > 0 for candidate in candidates),
            returned_seeds=sum(candidate[seed_key] for candidate in candidates),
            hit_and_observed_ik_success=sum(candidate[hit_key] and candidate['observed_ik_success']
                                             for candidate in candidates),
            miss_but_observed_ik_success=sum(not candidate[hit_key] and candidate['observed_ik_success']
                                              for candidate in candidates))
    summary['top_k'] = {
        name: dict(
            groups=sum(row['strategy'] == name for row in top_k_results),
            groups_with_any_path_valid=sum(row['strategy'] == name and row['top_k_any_path_valid']
                                            for row in top_k_results),
            groups_with_any_selected=sum(row['strategy'] == name and row['top_k_any_selected']
                                         for row in top_k_results))
        for name in ('G_stable_order', 'B_old_hit_first', 'B_new_hit_first')}
    output = dict(
        scope='Read-only replay of historical mobile inspection candidates with logged IK seed requests.',
        limitations=[
            'This is not the complete frozen pool of all old-map, new-map, and geometric station/view proposals.',
            'Candidates omitted by the original time-budgeted search are not represented.',
            'Top-K outcomes reuse historical downstream results; they are retrospective ranking proxies, not rerun IK/path outcomes.',
            'Seed-to-solution distance uses solutions observed under historical seeds; it is not a test of alternative-seed IK success or time.',
            'No IK service or robot simulation is called by this utility.'
        ],
        source_records=str(args.records), cases=case_numbers, model_config=str(args.model_config),
        old_map=str(args.old_map), new_map=str(args.new_map),
        top_k=top_k, candidate_count=len(candidates), summary=summary,
        top_k_groups=top_k_results, candidates=candidates)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    payload = json.dumps(output, indent=2, ensure_ascii=False, allow_nan=False) + '\n'
    with args.output.open('x', encoding='utf-8') as stream:
        stream.write(payload)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print(f'wrote {args.output}')


if __name__ == '__main__':
    main()
