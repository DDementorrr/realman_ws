#!/usr/bin/env python3
"""生成并检查四组可重复多目标域场景，不启动仿真。"""
import argparse
from itertools import combinations
import json
import math
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
CASES = (
    dict(name='domains2-seed3101', domains=2, domain_seed=2026120301, seed=2026120311),
    dict(name='domains2-seed3102', domains=2, domain_seed=2026120302, seed=2026120312),
    dict(name='domains3-seed3103', domains=3, domain_seed=2026120303, seed=2026120313),
    dict(name='domains3-seed3104', domains=3, domain_seed=2026120304, seed=2026120314),
)


def validate_case(case_dir):
    scene_dir = case_dir / 'scene'
    truth = json.loads((scene_dir / 'truth_scoring_only.json').read_text())
    collision = json.loads((scene_dir / 'collision_map.json').read_text())
    sdf_root = ET.parse(scene_dir / 'scene.sdf').getroot()
    world = sdf_root.find('world')
    models = {model.attrib['name']: model for model in world.findall('model')}
    errors = []
    ids = [item['id'] for item in truth['markers']]
    if len(ids) != len(set(ids)):
        errors.append('duplicate_marker_ids')
    sdf_marker_ids = {int(name.removeprefix('marker_')) for name in models
                      if name.startswith('marker_') and name.removeprefix('marker_').isdigit()}
    if sdf_marker_ids != set(ids):
        errors.append('sdf_marker_id_set_mismatch')
    if any(not (scene_dir/f'id{marker_id}.png').is_file() for marker_id in ids):
        errors.append('marker_texture_missing')
    domain_summaries = []
    centers = []
    for domain in truth['domains']:
        center = domain['center_world_xy_m']
        yaw = domain['wall_yaw_rad']
        tangent = [math.cos(yaw), math.sin(yaw)]
        normal = [-math.sin(yaw), math.cos(yaw)]
        centers.append(center)
        if any(abs(value) > 2.0 for value in center):
            errors.append(f"domain_{domain['domain_id']}_outside_4m_square")
        markers = [item for item in truth['markers'] if item['domain_id'] == domain['domain_id']]
        xy = [item['center_world_m'][:2] for item in markers]
        z = [item['center_world_m'][2] for item in markers]
        local_xy = []
        plane_offsets = []
        for point in xy:
            relative = [point[index] - center[index] for index in range(2)]
            local_xy.append([sum(relative[index] * basis[index] for index in range(2))
                             for basis in (tangent, normal)])
        x_span = max(value[0] for value in local_xy) - min(value[0] for value in local_xy)
        y_span = max(value[1] for value in local_xy) - min(value[1] for value in local_xy)
        z_span = max(z) - min(z)
        wall_offset = domain.get('target_wall_plane_offset_m', .012)
        plane_offsets = [value[1] + .35 for value in local_xy]
        pair_distances = [math.dist(a['center_world_m'], b['center_world_m'])
                          for a, b in combinations(markers, 2)]
        minimum_pair_distance = min(pair_distances, default=float('inf'))
        minimum_code_edge_gap = minimum_pair_distance - .05 * math.sqrt(2.)
        sdf_marker_position_errors = []
        sdf_marker_yaw_errors = []
        for marker in markers:
            model = models.get(f"marker_{marker['id']}")
            if model is None:
                continue
            pose = [float(value) for value in model.findtext('pose').split()]
            sdf_marker_position_errors.append(math.dist(pose[:3], marker['center_world_m']))
            sdf_marker_yaw_errors.append(abs(math.atan2(
                math.sin(pose[5] - yaw), math.cos(pose[5] - yaw))))
        sdf_marker_position_error = max(sdf_marker_position_errors, default=float('inf'))
        sdf_marker_yaw_error = max(sdf_marker_yaw_errors, default=float('inf'))
        domain_summaries.append(dict(domain_id=domain['domain_id'], target_count=len(markers),
            center_world_xy_m=center, marker_ids=sorted(item['id'] for item in markers),
            wall_local_xy_bounds_m=[[min(p[i] for p in local_xy), max(p[i] for p in local_xy)]
                                    for i in (0, 1)],
            wall_tangent_span_m=x_span, wall_normal_span_m=y_span,
            wall_plane_offset_bounds_m=[min(plane_offsets), max(plane_offsets)],
            wall_plane_max_error_m=max(abs(value-wall_offset) for value in plane_offsets),
            height_bounds_world_m=[min(z), max(z)], height_span_m=z_span,
            minimum_center_distance_m=minimum_pair_distance,
            minimum_code_edge_gap_m=minimum_code_edge_gap,
            sdf_marker_position_max_error_m=sdf_marker_position_error,
            sdf_marker_yaw_max_error_rad=sdf_marker_yaw_error))
        if (len(markers) not in (4, 5) or x_span > .700001 or y_span > .000001
                or z_span > .200001 or max(abs(value-wall_offset) for value in plane_offsets) > .000001
                or minimum_pair_distance < .12 or sdf_marker_position_error > 1e-9
                or sdf_marker_yaw_error > 1e-9):
            errors.append(f"domain_{domain['domain_id']}_target_bounds_invalid")
        wall_name = f"inspection_wall_{domain['domain_id']}"
        model = models.get(wall_name)
        if model is None:
            errors.append(f'missing_sdf_{wall_name}')
        else:
            wall_pose = [float(value) for value in model.findtext('pose').split()]
            expected_wall_pose = [center[0] - .35 * normal[0],
                                  center[1] - .35 * normal[1], .8]
            wall_position_error = math.dist(wall_pose[:3], expected_wall_pose)
            wall_yaw_error = abs(math.atan2(
                math.sin(wall_pose[5] - yaw), math.cos(wall_pose[5] - yaw)))
            domain_summaries[-1]['sdf_wall_position_error_m'] = wall_position_error
            domain_summaries[-1]['sdf_wall_yaw_error_rad'] = wall_yaw_error
            if wall_position_error > 1e-9 or wall_yaw_error > 1e-9:
                errors.append(f'sdf_wall_pose_mismatch_{domain["domain_id"]}')
    minimum_center_distance = min(
        ((sum((a[i] - b[i]) ** 2 for i in (0, 1)) ** .5)
         for i, a in enumerate(centers) for b in centers[i+1:]), default=float('inf'))
    if minimum_center_distance < 1.25:
        errors.append('target_domains_too_close')

    sdf_boxes = {}
    for name, model in models.items():
        collision_geom = model.find('link/collision/geometry/box/size')
        if collision_geom is None:
            continue
        pose = [float(part) for part in model.findtext('pose').split()]
        size = [float(part) for part in collision_geom.text.split()]
        sdf_boxes[name] = dict(name=name, center=pose[:3], size=size, yaw=pose[5])
    collision_boxes = {box['name']: box for box in collision['boxes']}
    if set(sdf_boxes) != set(collision_boxes):
        errors.append('sdf_collision_map_model_set_mismatch')
    for name in set(sdf_boxes) & set(collision_boxes):
        actual, expected = sdf_boxes[name], collision_boxes[name]
        if any(abs(a-b) > 1e-9 for a, b in zip(actual['center'], expected['center'])) or \
                any(abs(a-b) > 1e-9 for a, b in zip(actual['size'], expected['size'])) or \
                abs(actual['yaw']-expected['yaw']) > 1e-9:
            errors.append(f'sdf_collision_map_geometry_mismatch_{name}')
    return dict(case=case_dir.name, seeds=dict(point=truth['seed'], domain=truth['domain_seed']),
                domain_count=len(truth['domains']), minimum_center_distance_m=minimum_center_distance,
                domains=domain_summaries, sdf_collision_map_consistent=not any(
                    'sdf_collision_map' in error for error in errors), errors=errors)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path,
                        help='必须是尚不存在的新records目录')
    parser.add_argument('--seed-offset', type=int, default=0,
                        help='为四种已校正布局生成另一组种子，目录编号随偏移量变化')
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    summaries = []
    for template in CASES:
        case = dict(template)
        if args.seed_offset:
            base_number = int(case['name'].rsplit('seed', 1)[1]) + args.seed_offset
            case['name'] = case['name'].rsplit('seed', 1)[0] + f'seed{base_number}'
            case['seed'] += args.seed_offset
            case['domain_seed'] += args.seed_offset
        case_dir = output / case['name']
        scene_dir = case_dir / 'scene'
        case_dir.mkdir(parents=True, exist_ok=True)
        command = [sys.executable, str(ROOT/'scripts/inspection_sim/generate_scene.py'),
                   '--output', str(scene_dir), '--domains', str(case['domains']),
                   '--seed', str(case['seed']), '--domain-seed', str(case['domain_seed'])]
        result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
        (case_dir/'generate.log').write_text(result.stdout + result.stderr)
        (case_dir/'generate_exit_code').write_text(f'{result.returncode}\n')
        if result.returncode:
            raise SystemExit(f"generator failed for {case['name']}; see {case_dir/'generate.log'}")
        summary = validate_case(case_dir)
        summaries.append(summary)
        if summary['errors']:
            raise SystemExit(f"validation failed for {case['name']}: {summary['errors']}")
    report = dict(schema_version=1, generated_by='scripts/inspection_sim/prepare_multidomain_scenes.py',
                  target_domains_are_not_planned_base_stations=True, cases=summaries)
    (output/'scene_validation.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
