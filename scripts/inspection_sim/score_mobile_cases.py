#!/usr/bin/env python3
"""只在任务退出后读取仿真真值，统计固定用例的单站位任务结果。"""
import argparse
import json
import math
from pathlib import Path

import numpy as np


CAMERA_ROLL_DEG = (0.0, 90.0, 180.0, 270.0)
CAMERA_POSITION_TOLERANCE_M = 0.01
CAMERA_ORIENTATION_TOLERANCE_DEG = 2.0
JOINT_FEEDBACK_TOLERANCE_RAD = 0.02


def compare_camera_feedback(planned_view, capture):
    """Compare the confirmed camera target with the pose measured at capture."""
    expected = np.asarray(planned_view['camera_world'], dtype=float)
    observed = np.asarray(capture['observation']['camera_world'], dtype=float)
    if expected.shape != (4, 4) or observed.shape != (4, 4):
        return False, None, None
    position_error = float(np.linalg.norm(expected[:3, 3] - observed[:3, 3]))
    relative_rotation = expected[:3, :3].T @ observed[:3, :3]
    cosine = float(np.clip((np.trace(relative_rotation) - 1.0) / 2.0, -1.0, 1.0))
    orientation_error = math.degrees(math.acos(cosine))
    planned_joints = np.asarray(planned_view['q'], dtype=float)
    measured_joints = np.asarray(capture['observation']['q'], dtype=float)
    if planned_joints.shape != (6,) or measured_joints.shape != (6,):
        return False, position_error, orientation_error
    joint_error = float(np.max(np.abs(planned_joints - measured_joints)))
    matches = (position_error <= CAMERA_POSITION_TOLERANCE_M and
               orientation_error <= CAMERA_ORIENTATION_TOLERANCE_DEG and
               joint_error <= JOINT_FEEDBACK_TOLERANCE_RAD)
    return matches, position_error, orientation_error


def validate_truth_schema(path):
    """校验仅供评分使用的旧版或多目标域真值文件。"""
    truth = json.loads(path.read_text())
    required = {'seed', 'domain_seed', 'markers'}
    missing = sorted(required - truth.keys())
    if missing:
        raise ValueError(f'{path}: missing truth fields {missing}')
    ids = [marker['id'] for marker in truth['markers']]
    if len(ids) != len(set(ids)):
        raise ValueError(f'{path}: duplicate marker IDs')
    domains = truth.get('domains')
    if domains is not None:
        domain_ids = {domain['domain_id'] for domain in domains}
        marker_domains = {marker['domain_id'] for marker in truth['markers']}
        if marker_domains != domain_ids:
            raise ValueError(f'{path}: domain membership does not cover marker groups')
        for domain in domains:
            listed = set(domain['marker_ids'])
            actual = {marker['id'] for marker in truth['markers']
                      if marker['domain_id'] == domain['domain_id']}
            if listed != actual:
                raise ValueError(f'{path}: marker membership mismatch for domain {domain["domain_id"]}')
    return dict(path=str(path), schema_version=truth.get('schema_version', 1),
                marker_count=len(ids), domain_count=len(domains) if domains is not None else 1,
                marker_ids=sorted(ids), compatible=True)


def score(directory):
    truth = json.loads((directory/'scene/truth_scoring_only.json').read_text())
    expected = sorted(marker['id'] for marker in truth['markers'])
    summary = directory/'run/summary.json'
    report = json.loads(summary.read_text()) if summary.exists() else {}
    photos = sorted(mid for mid in report.get('photos', [])
                    if all((directory/f'run/id{mid}_photo{suffix}').is_file()
                           for suffix in ('_rgb.png', '.json')))
    required_home = all((directory/'run'/name).is_file()
                        for name in ('homestart_rgb.png', 'homestart.json',
                                     'base_arrival_home_rgb.png', 'base_arrival_home.json'))
    base_arrived = report.get('base_arrived', False)
    run = directory/'run'
    best = report.get('origin_pnp_best_group', {})
    group_evidence = (len(set(best.get('ids', [])) & set(expected)) >= min(2, len(expected))
                      and isinstance(best.get('yaw_rad'), (int, float))
                      and (run/'origin_pnp_best_group_rgb.png').is_file())
    per_target_evidence = all(
        all((run/name).is_file() for name in (
            f'id{mid}_remeasure_rgb.png',
            f'id{mid}_remeasure.json', f'id{mid}_confirmed_view.json'))
        for mid in expected)
    camera_roll_evidence = per_target_evidence
    camera_pose_feedback = {}
    if camera_roll_evidence:
        for mid in expected:
            view = json.loads((run/f'id{mid}_confirmed_view.json').read_text())
            photo = run/f'id{mid}_photo.json'
            if not photo.is_file():
                camera_roll_evidence = False
                break
            capture = json.loads(photo.read_text())
            roll = view.get('camera_roll_deg')
            pose_matches, position_error, orientation_error = compare_camera_feedback(view, capture)
            camera_pose_feedback[str(mid)] = dict(
                matches=pose_matches,
                position_error_m=position_error,
                orientation_error_deg=orientation_error)
            if (roll is None or min(abs(float(roll) - value)
                                    for value in (0., 90., 180., 270.)) > .1 or
                    view.get('camera_roll_mode') != 'optical_axis_local' or
                    not pose_matches):
                camera_roll_evidence = False
                break
    path_evidence = all((run/name).is_file() for name in (
        'selected_station.json', 'base_feedback.json', 'arm_feedback.json', 'events.jsonl'))
    success = ((directory/'exit_code').read_text().strip() == '0' and report.get('success', False)
               and base_arrived and required_home and group_evidence and per_target_evidence
               and camera_roll_evidence and path_evidence
               and report.get('origin_ids') == expected and photos == expected)
    return dict(case=directory.name, success=success, base_arrived=base_arrived, expected_ids=expected,
                photos=photos, domain_seed=truth['domain_seed'], point_seed=truth['seed'],
                domain_center_world_xy_m=truth['domain_center_world_xy_m'],
                required_home_evidence=required_home,
                group_pnp_evidence=group_evidence, camera_roll_evidence=camera_roll_evidence,
                camera_pose_feedback=camera_pose_feedback,
                per_target_evidence=per_target_evidence, path_evidence=path_evidence,
                actual_base_pose=report.get('actual_base_pose'), base_cost=report.get('measured_base_cost'),
                arm_total_rad=report.get('measured_arm_total_joint_travel_rad'),
                failure=None if success else report.get('failure', 'missing_or_incomplete_case_evidence'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('cases', nargs='*')
    parser.add_argument('--validate-truth-only', action='store_true')
    args = parser.parse_intermixed_args()
    if args.validate_truth_only:
        results = [validate_truth_schema(args.directory/name/'scene/truth_scoring_only.json')
                   for name in args.cases]
        print(json.dumps(dict(truth_schema_validation=results), indent=2)+'\n', end='')
        return 0
    if not args.cases:
        parser.error('provide one or more cases or use --validate-truth-only')
    results = [score(args.directory/name) for name in args.cases]
    total = len(results)
    passed = sum(result['success'] for result in results)
    arrivals = sum(result['base_arrived'] for result in results)
    value = dict(cases=results, total=total, passed=passed, success_rate=passed/total,
                 base_arrivals=arrivals, base_arrival_rate=arrivals/total)
    text = json.dumps(value, indent=2)+'\n'
    (args.directory/'mobile_acceptance.json').write_text(text)
    print(text, end='')
    return 0 if passed == total else 2


if __name__ == '__main__':
    raise SystemExit(main())
