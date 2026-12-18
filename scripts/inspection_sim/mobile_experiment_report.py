"""仿真巡检的实验统计和出处记录。"""

from collections import Counter
import hashlib
import json
import subprocess

import numpy as np

from inspection_core.costs import path_cost


def measured_motion(base_samples, arm_samples):
    """从仿真关节反馈计算底盘和机械臂实际行程。"""
    report = {}
    if base_samples:
        samples = np.array(base_samples)
        report['measured_base_cost'] = path_cost(samples[:, 1:])
        report['base_duration_sim_s'] = samples[-1, 0]-samples[0, 0]
    if arm_samples:
        samples = np.array(arm_samples)
        delta = np.abs(np.diff(samples[:, 1:], axis=0))
        report['measured_arm_joint_travel_rad'] = delta.sum(axis=0)
        report['measured_arm_total_joint_travel_rad'] = delta.sum()
    return report


def experiment_metadata(code_file, root, config, map_data, robot_model_sha256,
                        collision_map_sha256):
    """保留在线入口、配置、地图和 Git 版本的实验出处。"""
    return dict(
        code_file=str(code_file.resolve()),
        code_sha256=hashlib.sha256(code_file.read_bytes()).hexdigest(),
        robot_model_sha256=robot_model_sha256,
        collision_map_sha256=collision_map_sha256,
        configuration=str(config.resolve()),
        configuration_sha256=hashlib.sha256(config.read_bytes()).hexdigest(),
        map_directory=str(map_data.resolve()),
        map_manifest_sha256=hashlib.sha256((map_data/'manifest.json').read_bytes()).hexdigest(),
        git_revision=subprocess.run(['git', '-C', str(root), 'rev-parse', 'HEAD'],
            check=True, capture_output=True, text=True).stdout.strip(),
        simulation_only=True)


def candidate_pipeline_counts(ik_records, stats, json_default):
    """新增候选到选中各阶段计数，不改变历史 summary 字段含义。"""
    candidates = {}
    for record in ik_records:
        candidate_id = record.get('view_candidate_id')
        if candidate_id is None:
            continue
        candidates.setdefault(candidate_id, []).append(record)
    rejected = Counter()
    exact_requests = Counter()
    for records in candidates.values():
        result = records[0].get('prefilter_result', '')
        if result.startswith('rejected:'):
            rejected[result.split(':', 1)[1]] += 1
        for record in records:
            if record.get('seed_rank') is None or record.get('cache_hit') or record.get('sent') is False:
                continue
            request_key = (
                record.get('station'), record.get('base_height_m'),
                json.dumps(json_default(record.get('tcp_target_pose')), sort_keys=True),
                json.dumps(json_default(record.get('seed')), sort_keys=True), record.get('timeout_s'))
            exact_requests[request_key] += 1
    requested = [records for records in candidates.values()
                 if any(record.get('seed_rank') is not None for record in records)]
    return dict(
        generated_geometry_candidates=int(stats.get('candidate_count', 0)),
        prefilter_rejected_by_rule=dict(rejected),
        entered_ik_candidate_count=len(requested),
        logical_ik_requests=sum(record.get('seed_rank') is not None for record in ik_records),
        real_service_request_count=sum(record.get('seed_rank') is not None and
                                       not record.get('cache_hit') for record in ik_records),
        exact_duplicate_request_count=sum(count - 1 for count in exact_requests.values()
                                          if count > 1),
        exact_duplicate_request_scope='同一运行、站位编号、高度、TCP目标、Seed和timeout；avoid_collisions固定为true',
        cache_hit_count=sum(bool(record.get('cache_hit')) for record in ik_records),
        successful_cache_hit_count=sum(bool(record.get('cache_hit')) and
                                       bool(record.get('ik_success')) for record in ik_records),
        rejected_cache_hit_count=sum(bool(record.get('cache_hit')) and
                                     not bool(record.get('ik_success')) for record in ik_records),
        ik_success_count=sum(bool(record.get('ik_success')) for record in ik_records
                             if record.get('seed_rank') is not None and not record.get('cache_hit') and record.get('sent') is not False),
        collision_valid_count=sum(record.get('collision_valid') is True for record in ik_records),
        entered_path_check_count=sum(record.get('path_valid') is not None for record in ik_records),
        selected_candidate_count=len({record.get('view_candidate_id') for record in ik_records
                                      if record.get('selected')}))


def ik_request_summary(ik_records):
    by_roll = {}
    by_seed = {}
    prefilter_rejections = Counter()
    for record in ik_records:
        roll = str(record.get('camera_roll_deg'))
        group = by_roll.setdefault(roll, dict(candidates=0, requests=0, ik_successes=0,
                                              collision_valid=0, selected=0, total_ms=0.,
                                              successful_ms=0., failed_ms=0.,
                                              prefilter_rejections={},
                                              candidate_ids=set(), selected_candidate_ids=set()))
        candidate_id = record.get('view_candidate_id')
        if candidate_id is not None:
            group['candidate_ids'].add(candidate_id)
            if record.get('selected'):
                group['selected_candidate_ids'].add(candidate_id)
        rejection = record.get('prefilter_result', '')
        if rejection.startswith('rejected:'):
            reason = rejection.split(':', 1)[1]
            group['prefilter_rejections'][reason] = (
                group['prefilter_rejections'].get(reason, 0) + 1)
            prefilter_rejections[reason] += 1
        if record.get('seed_rank') is None or record.get('cache_hit') or record.get('sent') is False:
            continue
        group['requests'] += 1
        successful = bool(record.get('ik_success'))
        group['ik_successes'] += int(successful)
        group['collision_valid'] += int(record.get('collision_valid') is True)
        duration = float(record.get('ik_duration_ms', 0.))
        group['total_ms'] += duration
        group['successful_ms' if successful else 'failed_ms'] += duration
        seed_key = f"{record.get('seed_source')}:{record.get('seed_rank')}"
        seed_group = by_seed.setdefault(seed_key, dict(requests=0, successes=0, total_ms=0.))
        seed_group['requests'] += 1
        seed_group['successes'] += int(successful)
        seed_group['total_ms'] += duration
    for group in by_roll.values():
        group['candidates'] = len(group.pop('candidate_ids'))
        group['selected'] = len(group.pop('selected_candidate_ids'))
        requests = group['requests']
        successes = group['ik_successes']
        group['ik_success_rate'] = successes / requests if requests else None
        group['mean_success_ms'] = group['successful_ms'] / successes if successes else None
        failures = requests - successes
        group['mean_failure_ms'] = group['failed_ms'] / failures if failures else None
    for group in by_seed.values():
        group['success_rate'] = group['successes'] / group['requests'] if group['requests'] else None
    request_count = sum(record.get('seed_rank') is not None and not record.get('cache_hit') and record.get('sent') is not False
                        for record in ik_records)
    cache_hits = sum(bool(record.get('cache_hit')) for record in ik_records)
    total_ik_ms = sum(float(record.get('ik_duration_ms', 0.)) for record in ik_records
                      if record.get('seed_rank') is not None and not record.get('cache_hit') and record.get('sent') is not False)
    return dict(candidate_records=len(ik_records), by_camera_roll=by_roll,
                by_seed_source_and_rank=by_seed,
                prefilter_rejections=prefilter_rejections,
                selected_rolls=[record.get('camera_roll_deg') for record in ik_records
                                if record.get('selected') and record.get('seed_rank') is not None],
                requests=request_count, cache_hits=cache_hits, total_ik_ms=total_ik_ms)
