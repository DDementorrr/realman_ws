#!/usr/bin/env python3
"""逐例汇总恢复实验，原点与到站使用独立的触发分母。"""
import argparse
import json
from pathlib import Path


def read(path, fallback=None):
    return json.loads(path.read_text()) if path.is_file() and path.stat().st_size else fallback


def exit_code(root, name):
    path = root/name
    return int(path.read_text()) if path.is_file() else None


def summarize_case(root, phase):
    run = root/'run'
    summary = read(run/'summary.json', {})
    scan = read(run/'origin_scan_summary.json', {})
    score = read(root/'score.json', {})
    metrics = scan.get('scan_metrics') or summary.get('origin_scan_metrics') or {}
    first = metrics.get('recovery') or {}
    events_path = run/'events.jsonl'
    events = [json.loads(line) for line in events_path.read_text().splitlines()] if events_path.is_file() else []
    by_phase = {}
    for row in events:
        by_phase.setdefault(row['phase'], []).append(row)
    started = by_phase.get('arrival_probe_started', [])
    windows = by_phase.get('arrival_probe_window', [])
    missing = [row['id'] for row in windows if not row['passed']]
    arrival_recoveries = [read(path) for path in sorted(run.glob('id*_arrival_recovery.json'))]
    if phase == 'scan':
        coverage = score.get('every_domain_observed_at_origin')
        expected = sorted(mid for group in score.get('domains', [])
                          for mid in group['observed_ids'] + group['missing_ids'])
    else:
        coverage = (set(score['scanned_ids']) == set(score['expected_ids'])) if 'expected_ids' in score else None
        expected = score.get('expected_ids', [])
    recovery_ids = first.get('recovered_ids', [])
    if expected:
        recovery_ids = sorted(set(recovery_ids) & set(expected))
    capture_windows = by_phase.get('station_capture_window', [])
    targets = [row.get('id') for row in by_phase.get('photo_saved', [])]
    result = dict(case=root.name, process_exit=exit_code(root, 'exit_code'),
                  score_exit=exit_code(root, 'score.exit_code'), expected_count=len(expected),
                  first_scan_complete=(all(mid in first.get('first_scan_ids', []) for mid in expected)
                                       if expected and 'first_scan_ids' in first else None),
                  first_scan_ids=first.get('first_scan_ids'), origin_scan_s=metrics.get('scan_wall_s'),
                  origin_makeup_attempted=first.get('attempted', False), origin_extra_s=first.get('extra_wall_s'),
                  origin_outcome=first.get('outcome'), origin_recovered_ids=recovery_ids,
                  origin_final_coverage=coverage, planned=score.get('planning_passed'),
                  executed=score.get('execution_passed'), photo_acceptance=score.get('photo_acceptance_passed'),
                  stations=score.get('actual_stations'),
                  arrival_eligible=bool(by_phase.get('multistation_arrived')),
                  probes_started=len(started), probe_windows=len(windows), probe_windows_missing=missing,
                  alternate_triggers=len(arrival_recoveries),
                  alternate_motion_count=sum('view' in attempt and 'frames' in attempt
                      for row in arrival_recoveries for attempt in row['attempts']),
                  alternate_fresh_pnp_count=sum(row['outcome'] == 'fresh_target_observed'
                                                for row in arrival_recoveries),
                  alternate_extra_s=sum(row['extra_wall_s'] for row in arrival_recoveries),
                  photo_first_window_failed=sorted({row['id'] for row in capture_windows
                                                    if row['attempt'] == 1 and not row['passed']}),
                  photos=targets, arm_rad=score.get('measured_arm_total_rad'),
                  base=score.get('simulation_base_cost'), total_s=score.get('total_wall_s'),
                  failure_stage=score.get('failure_stage'), failure=score.get('failure'))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    data = {phase: [summarize_case(case, phase) for case in sorted((args.directory/phase).glob('[0-9]*'))
                   if (case/'score.exit_code').is_file()]
            for phase in ('scan', 'formal', 'confirmation')}
    print(json.dumps(data, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
