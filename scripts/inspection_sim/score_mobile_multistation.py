#!/usr/bin/env python3
"""任务退出后评分；运行器不读取评分真值。"""
import argparse
import json
from pathlib import Path

import numpy as np

from score_mobile_cases import CAMERA_ROLL_DEG, compare_camera_feedback, validate_truth_schema


def read_json(path, default):
    return json.loads(path.read_text()) if path.is_file() else default


def score(truth, directory):
    expected = set(validate_truth_schema(truth)['marker_ids'])
    exit_code = int((directory/'exit_code').read_text())
    run = directory/'run'
    summary = read_json(run/'summary.json', {})
    plan = read_json(run/'multistation_plan.json', {}).get('stations', [])
    execution = read_json(run/'multistation_execution.json', [])
    events_file = run/'events.jsonl'
    events = [json.loads(line) for line in events_file.read_text().splitlines()] if events_file.is_file() else []
    assigned = [mid for station in plan for mid in station['target_order']]
    scanned = set(summary.get('origin_ids', []))
    planned = summary.get('planning_passed', False) and scanned == expected and sorted(assigned) == sorted(expected)
    for station in plan:
        route = station['target_order']
        sequence = ['transport', *route, 'transport']
        segments = station['arm_segments']
        labels = [f'station{station["index"]}:{a}->{b}' for a, b in zip(sequence, sequence[1:])]
        planned &= (len(station['base_path']) >= 2 and [seg['label'] for seg in segments] == labels
                    and all(seg['accepted'] and seg['q_path'] for seg in segments)
                    and set(map(int, station['arm_views'])) == set(route))

    stops = []
    for station in execution:
        if 'actual_pose' in station:
            xy = np.asarray(station['actual_pose'][:2])
            if all(np.linalg.norm(xy - old) > .02 for old in stops):
                stops.append(xy)
    execution_ok = (planned and exit_code == 0 and summary.get('success', False)
                    and len(stops) >= 2 and len(execution) == len(plan)
                    and all(station['stage'] == 'complete' for station in execution))

    pictures = {}
    for mid in sorted(expected):
        photo = read_json(run/f'id{mid}_photo.json', {})
        remeasure = read_json(run/f'id{mid}_remeasure.json', {})
        view = read_json(run/f'id{mid}_confirmed_view.json', {})
        if not (photo and remeasure and view and (run/f'id{mid}_photo_rgb.png').is_file()
                and (run/f'id{mid}_remeasure_rgb.png').is_file()):
            pictures[mid] = dict(passed=False, reason='missing_photo_or_remeasurement')
            continue
        matches, xyz_err, rotation_err = compare_camera_feedback(view, photo)
        has_marker = photo['observation']['id'] == mid == remeasure['observation']['id']
        current_capture = photo['stamp_s'] > remeasure['stamp_s'] == view['measurement_stamp_s']
        roll_ok = (view['camera_roll_mode'] == 'optical_axis_local' and
                   min(abs(view['camera_roll_deg'] - roll) for roll in CAMERA_ROLL_DEG) <= .1)
        pictures[mid] = dict(passed=matches and has_marker and current_capture and roll_ok,
                             position_error_m=xyz_err, orientation_error_deg=rotation_err,
                             marker_matches=has_marker, fresh_after_remeasurement=current_capture,
                             optical_roll_ok=roll_ok)

    photos = set(summary.get('photos', []))
    photo_ok = photos == expected and all(row['passed'] for row in pictures.values())
    executed_labels = {event['label'] for event in events if event['phase'] == 'multistation_arm_execution'}
    arm_segments = [event for event in events if event['phase'] == 'multistation_arm_path'
                    and event['path_phase'] == 'execution' and event['accepted']
                    and event['label'] in executed_labels]
    # 执行证据包括实测到站、各站复测、逐目标连续路径及驶离前收臂。
    for station in execution:
        number = station['index']
        prefix = f'station{number}:'
        route = station['target_order']
        execution_ok &= (
            len(station.get('driven_path', [])) >= 2
            and 'actual_pose' in station
            and (run/f'station{number:02d}_arrival_pnp.json').is_file()
            and all(any(row['label'].startswith(prefix) and row['label'].endswith(f'->confirmed_{mid}')
                        for row in arm_segments) for mid in route)
            and any(row['label'] == f'{prefix}{route[-1]}->transport' for row in arm_segments))
    failure = summary.get('failure')
    if not summary:
        failure = (directory/'task.log').read_text().splitlines()[-1]
    return dict(case=directory.name, exit_code=exit_code, expected_ids=sorted(expected),
                scanned_ids=sorted(scanned), planning_passed=bool(planned), execution_passed=bool(execution_ok),
                photo_acceptance_passed=photo_ok, planned_stations=len(plan), actual_stations=len(stops),
                photos=sorted(photos), photo_results=pictures,
                simulation_base_cost=summary.get('measured_base_cost'),
                arm_station_paths_rad=sum(row['joint_travel_rad'] for row in arm_segments) if arm_segments else None,
                measured_arm_total_rad=summary.get('measured_arm_total_joint_travel_rad'),
                total_wall_s=summary.get('end_to_end_wall_s'), failure_stage=summary.get('failure_stage', 'startup'),
                failure=failure, last_station=execution[-1]['index'] if execution else None,
                last_station_stage=execution[-1]['stage'] if execution else None,
                passed=bool(planned and execution_ok and photo_ok))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene', type=Path)
    parser.add_argument('directory', type=Path)
    args = parser.parse_args()
    result = score(args.scene/'truth_scoring_only.json', args.directory)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0 if result['passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
