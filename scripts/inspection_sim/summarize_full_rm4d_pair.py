#!/usr/bin/env python3
"""把完整任务的实际搜索分支和失败等待的计数项列出，不作因果估计。"""
import argparse
from collections import Counter
import itertools
import json
from pathlib import Path

from summarize_multistation_ik import real, requests, summarize, tally


def read(path, default):
    return json.loads(path.read_text()) if path.is_file() else default


def first_difference(a, b):
    absent = object()
    for i, (x, y) in enumerate(itertools.zip_longest(a, b, fillvalue=absent), 1):
        if x != y:
            return dict(index=i, old=None if x is absent else x, new=None if y is absent else y)
    return None


def run_record(run):
    folder = run/'run'
    rows = requests(folder)
    actual = [row for row in rows if real(row)]
    stages = dict(pre_departure=tally([row for row in rows if row['view_candidate_id'].startswith('multistation_plan:')]),
                  after_arrival=tally([row for row in rows if not row['view_candidate_id'].startswith('multistation_plan:')]))
    unique_seed_inputs = {
        (row['view_candidate_id'], tuple(row['seed'])) for row in actual
    }
    world_candidates = {json.dumps([row['tcp_target_pose'], row.get('station_xy_yaw'),
                                    row['base_height_m']]) for row in actual}
    seeds_by_candidate = Counter(row['view_candidate_id'] for row in actual if row['seed_source'] == 'rm4d')
    first_rows = {}
    for row in actual:
        first_rows.setdefault(row['view_candidate_id'], row)

    events = folder/'events.jsonl'
    events = [json.loads(line) for line in events.read_text().splitlines()] if events.is_file() else []
    score = read(run/'score.json', {})
    summary = read(folder/'summary.json', {})
    plan = read(folder/'multistation_plan.json', {})
    scan_coverage = [e['ids'] for e in events if e['phase'] == 'origin_observation']
    site_attempts = [{k: event[k] for k in ('site', 'height', 'accepted')}
                     for event in events if event['phase'] == 'multistation_base_path']
    return dict(directory=str(run), score=score, tally=summarize(folder), stages=stages,
                origin_scan_ids=scan_coverage, origin_best_group=summary.get('origin_pnp_best_group'),
                station_attempts=site_attempts, exact_tcp_site_count=len(world_candidates),
                map_provided_before_normalization=sum(row.get('rm4d_seed_count', 0) for row in first_rows.values()),
                map_listed_after_normalization=sum(row.get('rm4d_seed_count_in_request_list', 0)
                                                  for row in first_rows.values()),
                map_attempts_per_candidate_histogram=dict(Counter(seeds_by_candidate.get(cid, 0)
                                                                 for cid in first_rows)),
                duplicate_input_slots_within_candidate=len(actual)-len(unique_seed_inputs),
                first_ik=[{k: actual[0][k] for k in ('view_candidate_id', 'station_xy_yaw', 'base_height_m',
                                                     'current_q', 'tcp_target_pose', 'seed_source')}]
                if actual else [],
                planned_stops=[dict(index=s['index'], pose=s['pose'], height=s['height_hint_m'],
                                    target_order=s['target_order']) for s in plan.get('stations', [])],
                actual_stops=summary.get('stations', []),
                planning_wall_s=summary.get('task_planning_wall_s'))


def failure_wait_decomposition(old, new):
    keys = ('candidates', 'requests_per_candidate', 'failure_ratio', 'mean_failure_wait_ms')

    def factors(row):
        if not row['requests'] or not row['failure_requests']:
            return None
        return [row['candidates'], row['requests_per_candidate'],
                row['failure_requests']/row['requests'], row['failure_wait_ms']/row['failure_requests']]

    a, b = factors(old), factors(new)
    if a is None or b is None:
        return dict(note='one run has no requests or no failed requests; factors are not all defined')
    import math
    factors_current = a.copy()
    contributions = {}
    for index, key in enumerate(keys):
        before = math.prod(factors_current)
        factors_current[index] = b[index]
        contributions[key] = math.prod(factors_current)-before
    return dict(old=dict(zip(keys, a)), new=dict(zip(keys, b)), contributions_ms=contributions,
                note='algebraic, order-dependent sequential substitution; not causal')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('experiment', type=Path)
    args = parser.parse_args()
    cases = []
    for case in (3103, 3104):
        old, new = [run_record(args.experiment/f'full-{case}-{label}') for label in ('old','new')]
        cases.append(dict(case=case, old=old, new=new,
                          first_scan_id_difference=first_difference(old['origin_scan_ids'], new['origin_scan_ids']),
                          first_station_attempt_difference=first_difference(old['station_attempts'], new['station_attempts']),
                          first_ik_difference=first_difference(old['first_ik'], new['first_ik']),
                          decomposition=failure_wait_decomposition(old['tally']['totals'], new['tally']['totals']),
                          by_stage_decomposition={stage: failure_wait_decomposition(old['stages'][stage], new['stages'][stage])
                                                  for stage in old['stages']}))
    print(json.dumps(cases, indent=2))


if __name__ == '__main__':
    main()
