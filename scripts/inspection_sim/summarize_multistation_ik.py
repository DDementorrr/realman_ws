#!/usr/bin/env python3
"""只读统计 IK 请求；旧日志不根据耗时反推 MoveIt 错误码。"""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path


def requests(folder):
    path = folder/'ik_requests.jsonl'
    return [json.loads(line) for line in path.read_text().splitlines()] if path.is_file() else []


def real(row):
    return row.get('seed_rank') is not None and not row.get('cache_hit', False) and row.get('sent', True)


def code_bucket(row):
    if row.get('transport_status'):
        return row['transport_status']
    code = row.get('error_code')
    if row.get('ik_success'):
        return 'success_response'
    return {-6: 'timed_out', -31: 'no_ik_solution', None: 'unknown_error_code'}.get(code, f'moveit_code_{code}')


def tally(rows):
    real_rows = [row for row in rows if real(row)]
    by_candidate = Counter(row['view_candidate_id'] for row in real_rows)
    result = dict(log_rows=len(rows), prefilter=sum(row.get('prefilter_result', '').startswith('rejected:') for row in rows),
                  cache_hits=sum(bool(row.get('cache_hit')) for row in rows),
                  service_not_sent=sum(row.get('sent') is False for row in rows),
                  logged_candidates=len({row['view_candidate_id'] for row in rows}),
                  candidates=len(by_candidate), requests=len(real_rows),
                  requests_per_candidate=len(real_rows)/len(by_candidate) if by_candidate else None,
                  attempts_histogram=dict(Counter(by_candidate.values())),
                  rm4d_sent=sum(row.get('seed_source') == 'rm4d' for row in real_rows),
                  duplicate_solution_responses=sum(row.get('ik_reason') == 'duplicate_solution' for row in real_rows))
    result['success_responses'] = sum(bool(row['ik_success']) for row in real_rows)
    result['failure_requests'] = len(real_rows) - result['success_responses']
    result['success_wait_ms'] = sum(row['ik_duration_ms'] for row in real_rows if row['ik_success'])
    result['failure_wait_ms'] = sum(row['ik_duration_ms'] for row in real_rows if not row['ik_success'])
    result['ik_validation_reasons'] = dict(Counter(row.get('ik_reason', 'unknown') for row in real_rows))
    result['view_rejections'] = dict(Counter(row.get('view_reason', 'unknown')
                                             for row in real_rows if row.get('view_valid') is False))
    result['unsent_transport_classes'] = dict(Counter(row['transport_status'] for row in rows
                                                      if row.get('sent') is False and row.get('transport_status')))
    result['response_classes'] = dict(Counter(code_bucket(row) for row in real_rows))
    result['response_class_wait_ms'] = {kind: sum(row['ik_duration_ms'] for row in real_rows if code_bucket(row) == kind)
                                       for kind in result['response_classes']}
    for name, predicate in {
        'solver_success': lambda row: row['ik_success'],
        'fk_state_passed': lambda row: row.get('collision_valid') is True,
        'view_passed_known': lambda row: row.get('view_valid') is True or row.get('path_valid') is not None,
        'path_passed': lambda row: row.get('path_valid') is True,
        'selected': lambda row: row.get('selected') is True,
    }.items():
        passed = [row for row in real_rows if predicate(row)]
        result[f'{name}_requests'] = len(passed)
        result[f'{name}_candidates'] = len({row['view_candidate_id'] for row in passed})
    return result


def summarize(folder):
    rows = requests(folder)
    grouped = defaultdict(list)
    by_candidate = defaultdict(list)
    for row in rows:
        by_candidate[row['view_candidate_id']].append(row)
        stage, target, _ = row['view_candidate_id'].rsplit(':', 2)
        region = 'pre_departure' if stage == 'multistation_plan' else 'after_arrival'
        site = row.get('station_xy_yaw')
        for key in ((region,), (region, row['station'], tuple(site) if site else None),
                    (region, row['station'], tuple(site) if site else None, target),
                    (region, row['station'], tuple(site) if site else None, target, row.get('seed_source'))):
            grouped[key].append(row)
    details = []
    for candidate, group in by_candidate.items():
        measured = [row for row in group if real(row)]
        details.append(dict(id=candidate, station=group[0]['station'],
                            station_xy_yaw=group[0].get('station_xy_yaw'), height=group[0]['base_height_m'],
                            requests=len(measured), by_seed=dict(Counter(row['seed_source'] for row in measured)),
                            success=sum(bool(row['ik_success']) for row in measured),
                            wait_ms=sum(row['ik_duration_ms'] for row in measured),
                            at_least_one_fk_state_pass=any(row.get('collision_valid') is True for row in measured),
                            at_least_one_path_pass=any(row.get('path_valid') is True for row in measured)))
    return dict(run=str(folder), totals=tally(rows),
                groups=[dict(key=key, **tally(group)) for key, group in grouped.items()], by_candidate=details)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    args = parser.parse_args()
    print(json.dumps([summarize(run) for run in args.runs], indent=2))


if __name__ == '__main__':
    main()
